"""Stage 2: Masked 1D Peak Detector, OS-CFAR Noise Floor & Bias-Corrected Fine Frequency.

Operates directly on the natural-order streaming spectrum [0..1791] from Stage 1's 8-bank ring:
- Exact 36-bit Mag^2 = I18^2 + Q18^2 (2 x 18x18 DSPs)
- Mode-S +-1.1 MHz band mask (shifted by -f_LO_off) + programmable DC notch
- Per-bin persistent CW spur blanker (2048 x 18-bit E6M12 slow background tracker)
- Burst-immune CLZ-histogram OS-CFAR noise floor (median / ln(2) + asymmetric temporal tracker)
- 1D local-max peak detector with optional temporal persistence filter (Open Risk #2)
- Bias-corrected parabolic frequency estimator (32-entry LUT for sinc^2 2x spacing -> <45 Hz bias)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import CoreParams, RuntimeCsr
from .fixed_point import IntArray, dsp_mul18, pack_e6m12, sat_signed, unpack_e6m12


@dataclass(frozen=True)
class DetectionTrigger:
    """Trigger queued from Stage 2 into Stage 3's 64x72 Trigger FIFO."""

    hop_win_start: int  # Sample index of the 896-sample FFT window start
    start_sample_cnt: int  # Stage 4 1,160-sample read start (hop_win_start - 128)
    peak_bin: int  # 0..1791
    delta_q15: int  # Bias-corrected sub-bin offset in Q1.15 ([-16384, +16384])
    freq_norm_q1_31: int  # Signed Q1.31 cycles/sample ([-0.5, +0.5))
    nco_step_u28: int  # Unsigned 28-bit NCO phase increment (mod 2^28)
    peak_power_u36: int  # Peak Mag^2 (36-bit unsigned)
    noise_floor_u36: int  # Mean bin noise power estimate (36-bit unsigned)
    emit_sample_cnt: int  # Global sample counter when trigger enters Stage 3 FIFO


def _build_parabolic_bias_lut(entries: int = 32) -> IntArray:
    """Build 32-entry odd-symmetric bias-correction LUT for 2x-spaced rectangular window |X|^2.

    For a rectangular 896-sample window zero-padded 2x (1,792 bins), a tone at true offset
    d in [0, 0.5] sub-bins produces bin powers:
      P[k-1] = sinc^2((d + 1)/2), P[k] = sinc^2(d/2), P[k+1] = sinc^2((d - 1)/2).
    Raw parabolic interpolation d_raw(d) underestimates true d by up to ~350 Hz.
    We invert d_raw(d) monotonically onto 32 uniform points of d_raw in [0, 0.5] in Q1.15.
    """
    d_true = np.linspace(0.0, 0.5, 4097)
    # np.sinc(x) = sin(pi*x)/(pi*x)
    p_m = np.sinc((d_true + 1.0) * 0.5) ** 2
    p_0 = np.sinc(d_true * 0.5) ** 2
    p_p = np.sinc((d_true - 1.0) * 0.5) ** 2
    denom = 2.0 * (p_m - 2.0 * p_0 + p_p)
    d_raw = np.where(np.abs(denom) > 1e-12, (p_m - p_p) / denom, 0.0)
    # Invert monotonic mapping d_raw -> d_true
    d_raw_grid = np.linspace(0.0, 0.5, entries + 1)
    d_corr_grid = np.interp(d_raw_grid, d_raw, d_true)
    return np.rint(d_corr_grid * (1 << 15)).astype(np.int64)


PARABOLIC_BIAS_LUT_Q15: IntArray = _build_parabolic_bias_lut(32)


def parabolic_freq_offset_q15(
    p_minus: int,
    p_zero: int,
    p_plus: int,
    use_sqrt: bool = False,
) -> int:
    """Compute bias-corrected sub-bin offset in signed Q1.15 ([-16384, +16384] == [-0.5, +0.5])."""
    if use_sqrt:
        a = math.sqrt(max(0, p_minus))
        b = math.sqrt(max(0, p_zero))
        c = math.sqrt(max(0, p_plus))
        denom = 2.0 * (a - 2.0 * b + c)
        if abs(denom) < 1e-12:
            return 0
        delta = (a - c) / denom
        delta = max(-0.5, min(0.5, delta))
        return int(round(delta * (1 << 15)))

    num = int(p_minus) - int(p_plus)
    denom_i = 2 * (int(p_minus) - 2 * int(p_zero) + int(p_plus))
    if denom_i >= 0:  # Not a concave peak
        return 0
    # Compute raw delta in Q1.15 (exact integer division)
    # Note: denom_i < 0, so sign(delta) = sign(-num) = sign(p_plus - p_minus)
    abs_num = abs(num)
    abs_den = -denom_i
    raw_abs_q15 = (abs_num << 15) // abs_den
    if raw_abs_q15 > 16384:
        raw_abs_q15 = 16384

    # 32-entry linear interpolation over [0..16384]: index = raw_abs_q15 >> 9 (0..32)
    idx = raw_abs_q15 >> 9
    frac = raw_abs_q15 & 0x1FF
    if idx >= 32:
        corr_abs = int(PARABOLIC_BIAS_LUT_Q15[32])
    else:
        y0 = int(PARABOLIC_BIAS_LUT_Q15[idx])
        y1 = int(PARABOLIC_BIAS_LUT_Q15[idx + 1])
        corr_abs = y0 + (((y1 - y0) * frac + 256) >> 9)

    # If p_plus > p_minus, peak lies to the right (+delta); else left (-delta)
    return corr_abs if num < 0 else -corr_abs


def bin_delta_to_freq_codes(peak_bin: int, delta_q15: int, n_zp: int = 1792) -> tuple[int, int]:
    """Convert (peak_bin, delta_q15) to signed Q1.31 cycles/sample and U28 NCO step."""
    # Signed bin index in [-n_zp/2, +n_zp/2)
    signed_bin = peak_bin - n_zp if peak_bin >= (n_zp // 2) else peak_bin
    # Normalized frequency f_norm = (signed_bin + delta_q15 / 2^15) / n_zp in [-0.5, +0.5)
    # Q1.31 = round(f_norm * 2^31)
    # Exact integer arithmetic: ((signed_bin << 15) + delta_q15) * 2^16 / n_zp
    num_q15 = (signed_bin << 15) + int(delta_q15)
    freq_q1_31 = int(round((num_q15 * (1 << 16)) / n_zp))
    freq_q1_31 = sat_signed(freq_q1_31, 32)
    # U28 NCO step: wraps signed cycles/sample * 2^28 mod 2^28
    # Note: freq_q1_31 represents cycles/sample * 2^31 -> arithmetic >> 3 gives * 2^28
    nco_step_u28 = ((freq_q1_31 + 4) >> 3) & ((1 << 28) - 1)
    return freq_q1_31, nco_step_u28


def _os_cfar_clz_median(powers_u36: IntArray) -> int:
    """Multiplier-free 64-bin CLZ+top-bit histogram OS-CFAR mean-bin-power estimator.

    Uses 2 sub-bins per octave (CLZ + next MSB bit -> 72 bins covering 36-bit range, 1.5 dB step)
    with linear interpolation inside the median bin, scaled by 1/ln(2) (exponential -> mean).
    """
    n = powers_u36.shape[0]
    if n == 0:
        return 1

    # Compute half-octave bucket index: 0 for 0, else 2*(bit_length-1) + top_frac_bit
    # Vectorized bit_length via frexp on float64 (exact for all 36-bit ints < 2^53)
    nz = powers_u36 > 0
    buckets = np.zeros(n, dtype=np.int64)
    if np.any(nz):
        vals = powers_u36[nz]
        # Exact floor(log2(vals)) for uint36
        mant, exp = np.frexp(vals.astype(np.float64))
        msb = exp - 1  # floor(log2(val)), 0..35
        # Top fractional bit: 1 if mant >= 0.75 (i.e. val >= 1.5 * 2^msb)
        half_bit = (mant >= 0.75).astype(np.int64)
        buckets[nz] = 2 * msb + half_bit + 1

    hist = np.bincount(buckets, minlength=74)
    target = n // 2
    cum = 0
    med_b = 0
    for b in range(hist.shape[0]):
        cnt = int(hist[b])
        if cum + cnt > target:
            med_b = b
            break
        cum += cnt

    if med_b == 0:
        return 1

    # Reconstruct median value with linear interpolation inside the half-octave bucket
    cnt_b = max(1, int(hist[med_b]))
    frac_in_bin = (target - cum) / cnt_b
    msb_idx = (med_b - 1) >> 1
    is_upper = (med_b - 1) & 1
    base = 1 << msb_idx
    if is_upper:
        lo_val = base + (base >> 1)  # 1.5 * 2^msb
        span = base >> 1  # 0.5 * 2^msb
    else:
        lo_val = base  # 1.0 * 2^msb
        span = base >> 1  # 0.5 * 2^msb
    med_est = lo_val + frac_in_bin * max(1, span)
    # Exponential distribution: mean = median / ln(2) ~= 1.4427 * median, minus ~2.2% concave
    # half-octave linear-interpolation bias -> exact calibrated hardware constant 181/128
    mean_est = int(round(med_est * 181.0 / 128.0))
    return max(1, mean_est)


class Stage2PeakDetector:
    """Bit-accurate Stage 2: Mag^2, band/spur mask, OS-CFAR, 1D peak & fine frequency."""

    def __init__(self, core: CoreParams, csr: RuntimeCsr) -> None:
        self.core = core
        self.csr = csr
        self.n_zp = core.fft_zp_bins  # 1,792

        # Build static Mode-S search mask & flat passband (<= 3 MHz) CFAR mask
        freqs = np.arange(self.n_zp, dtype=np.float64)
        freqs = np.where(freqs >= self.n_zp // 2, freqs - self.n_zp, freqs) * core.bin_spacing_hz
        center = -csr.lo_offset_hz
        self.modes_mask = np.abs(freqs - center) <= csr.modes_half_bw_hz
        self.cfar_mask = np.abs(freqs) <= 3_000_000.0

        if csr.enable_dc_notch and csr.dc_notch_half_bins >= 0:
            notch_k = csr.dc_notch_half_bins
            for dk in range(-notch_k, notch_k + 1):
                b = dk % self.n_zp
                self.modes_mask[b] = False
                self.cfar_mask[b] = False

        self.det_mult_q8 = int(round((10.0 ** (csr.det_snr_db / 10.0)) * 256.0))
        self.pre_mult_q8 = int(round((10.0 ** (csr.persist_pre_snr_db / 10.0)) * 256.0))
        self.spur_mult_q8 = int(round((10.0 ** (csr.spur_thresh_db / 10.0)) * 256.0))

        # Dynamic state
        self.noise_floor_u36: int = 0
        self._noise_floor_acc: int = 0  # Fractional Q36.<os_cfar_alpha_shift> leaky accumulator (no deadband)
        self._quiet_hops: int = 0
        self.spur_bg_e6m12: IntArray = np.zeros(2048, dtype=np.int64)
        self.spur_initialized: bool = False
        self.hop_count: int = 0

        # 3-hop history for 1D local time-max detection: (win_start, k_max, p_m, p_0, p_p, noise, persist)
        self._hist: list[tuple[int, int, int, int, int, int, int]] = []
        self._persist_run: int = 0
        self._persist_last_bin: int = -100

    def reset(self) -> None:
        self.noise_floor_u36 = 0
        self._noise_floor_acc = 0
        self._quiet_hops = 0
        self.spur_bg_e6m12.fill(0)
        self.spur_initialized = False
        self.hop_count = 0
        self._hist.clear()
        self._persist_run = 0
        self._persist_last_bin = -100

    def process_hop(
        self,
        win_start: int,
        mag_re_18: IntArray,
        mag_im_18: IntArray,
    ) -> DetectionTrigger | None:
        """Process one 1,792-bin spectrum from Stage 1 and emit a trigger on a 1D time peak."""
        # Exact 36-bit Mag^2 = I^2 + Q^2 (2 x 18x18 DSPs)
        power_u36 = dsp_mul18(mag_re_18, mag_re_18) + dsp_mul18(mag_im_18, mag_im_18)

        # 1. Compute masked 1D max over Mode-S search band first (to gate OS-CFAR on active bursts)
        if self.csr.enable_spur_blanker and self.spur_initialized and self.noise_floor_u36 > 0:
            bg_lin = np.array(
                [unpack_e6m12(int(c)) for c in self.spur_bg_e6m12[: self.n_zp]],
                dtype=np.int64,
            )
            spur_masked = (bg_lin << 8) > (self.noise_floor_u36 * self.spur_mult_q8)
        else:
            bg_lin = None
            spur_masked = np.zeros(self.n_zp, dtype=bool)

        search_mask = self.modes_mask & (~spur_masked)
        masked_power = np.where(search_mask, power_u36, -1)
        k_max = int(np.argmax(masked_power))
        p_0 = int(power_u36[k_max])
        p_m = int(power_u36[(k_max - 1) % self.n_zp])
        p_p = int(power_u36[(k_max + 1) % self.n_zp])

        # 2. Burst-gated OS-CFAR noise floor over flat passband (excluding persistent spur bins)
        cfar_valid = self.cfar_mask & (~spur_masked)
        inst_noise = _os_cfar_clz_median(power_u36[cfar_valid])

        burst_active = (
            self.noise_floor_u36 > 0
            and p_0 > ((self.noise_floor_u36 * self.pre_mult_q8) >> 8)
        )

        shift = self.csr.os_cfar_alpha_shift
        if self.hop_count == 0 or self.noise_floor_u36 == 0:
            self.noise_floor_u36 = inst_noise
            self._noise_floor_acc = inst_noise << shift
            self._quiet_hops = 1
        elif not burst_active:
            # Burst-gated symmetric fractional leaky tracker (Q36.<shift>, zero integer deadband):
            # Uses 32-hop startup fast-lock (1/8) to wash out hop-0 variance in 0.5 ms, then 2^-shift.
            clamped_inst = min(inst_noise, self.noise_floor_u36 << 1)
            if self._quiet_hops < 32 and shift > 3:
                fast_mult = 1 << (shift - 3)
                self._noise_floor_acc += (clamped_inst - self.noise_floor_u36) * fast_mult
            else:
                self._noise_floor_acc += clamped_inst - self.noise_floor_u36
            self._quiet_hops += 1
            half = 1 << (shift - 1)
            self.noise_floor_u36 = max(1, (self._noise_floor_acc + half) >> shift)

        # 3. Update per-bin CW spur tracker (2048 x 18-bit E6M12)
        if self.csr.enable_spur_blanker:
            if not self.spur_initialized:
                seed_code = pack_e6m12(self.noise_floor_u36)
                self.spur_bg_e6m12[: self.n_zp] = seed_code
                self.spur_initialized = True
            else:
                assert bg_lin is not None
                # Clamp per-hop power to 4x global noise (+6.0 dB) so a bin must exceed +6 dB
                # for >72% continuous duty cycle to trip the 5.0 dB (3.16x) CW spur blanker:
                # 100% duty-cycle CW spurs blank cleanly while dense ADS-B bursts can never self-blank.
                cap = max(16, self.noise_floor_u36 * 4)
                clamped = np.minimum(power_u36, cap)
                s_shift = self.csr.spur_alpha_shift
                bg_next = bg_lin + ((clamped - bg_lin) >> s_shift)
                self.spur_bg_e6m12[: self.n_zp] = [pack_e6m12(int(v)) for v in bg_next]

        # Track temporal persistence (consecutive hops with peak above pre-threshold in nearby bin)
        pre_thresh = (self.noise_floor_u36 * self.pre_mult_q8) >> 8
        bin_dist = min(abs(k_max - self._persist_last_bin), self.n_zp - abs(k_max - self._persist_last_bin))
        if p_0 > pre_thresh:
            if bin_dist <= 2:
                self._persist_run += 1
            else:
                self._persist_run = 1
            self._persist_last_bin = k_max
        else:
            self._persist_run = 0
            self._persist_last_bin = -100

        self._hist.append((win_start, k_max, p_m, p_0, p_p, self.noise_floor_u36, self._persist_run))
        if len(self._hist) > 3:
            self._hist.pop(0)
        self.hop_count += 1

        # Need 3 hops (m-2, m-1, m) to confirm a 1D local time maximum at m-1
        if len(self._hist) < 3:
            return None

        prev2 = self._hist[0]
        cand = self._hist[1]
        curr = self._hist[2]

        cand_win_start, cand_k, cand_pm, cand_p0, cand_pp, cand_noise, cand_persist = cand
        det_thresh = (cand_noise * self.det_mult_q8) >> 8

        is_local_max = cand_p0 > det_thresh and cand_p0 >= prev2[3] and cand_p0 > curr[3]
        if not is_local_max:
            return None

        # Optional temporal persistence check (Open Risk #2: reject 12 us DME pulses)
        if self.csr.min_persist_hops > 1:
            # Look at max persistence reached at candidate or immediately following hop
            max_persist = max(cand_persist, curr[6] if abs(curr[1] - cand_k) <= 2 else 0)
            if max_persist < self.csr.min_persist_hops:
                return None

        # Need sufficient history before cand_win_start for 1,160-sample centered window
        start_sample_cnt = cand_win_start - 128
        if start_sample_cnt < 0:
            return None

        delta_q15 = parabolic_freq_offset_q15(
            cand_pm, cand_p0, cand_pp, use_sqrt=self.csr.use_sqrt_parabolic
        )
        freq_q1_31, nco_step = bin_delta_to_freq_codes(cand_k, delta_q15, self.n_zp)

        # Trigger is emitted at the end of current hop `curr` (which finished samples up to win_start + 896 + 128)
        # Note 1-hop 8-bank pipeline latency: curr finishes input hop (curr_win_start/128 + 7)
        emit_sample_cnt = curr[0] + self.core.payload_samples + self.core.fft_n
        return DetectionTrigger(
            hop_win_start=cand_win_start,
            start_sample_cnt=start_sample_cnt,
            peak_bin=cand_k,
            delta_q15=delta_q15,
            freq_norm_q1_31=freq_q1_31,
            nco_step_u28=nco_step,
            peak_power_u36=cand_p0,
            noise_floor_u36=cand_noise,
            emit_sample_cnt=emit_sample_cnt,
        )
