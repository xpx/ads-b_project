"""Stage 4: 2-Pass Coherent Mixer, Centered-896 CORDIC Phase Sync & Manchester Matched Filter.

Implements the exact 2-pass architecture from doc/fpga_architecture.md §2 & §2.1:
- Reads 1,160 samples [0..1159] from Stage 3 ring buffer (centered 896 payload at [128..1023]).
- 28-bit DDS/NCO with 1024x18 quarter-wave Q1.17 LUT (0.03 Hz frequency step) + <=18x18 4-mult mixer.
- Pass 1 (1,160 cycles): phi_0 = 0 -> accumulates complex sum Z over centered [128..1023] in Q12.16.
  (Optional Open Risk #3 toggle: 2-half Z1/Z2 residual frequency polishing.)
- Phase Extraction (18 cycles): CLZ-normalizes (Z_re, Z_im) to 18-bit -> 16-iter 0-DSP CORDIC atan2.
- Pass 2 (1,160 cycles): re-reads 1,160 samples through same NCO seeded with phi_0 = +theta_mid
  (multiplying by exp(-j*(n*w + theta_mid)) to align residual carrier onto +I axis), feeding real
  output r[n] into the multiplier-free Manchester matched filter:
      m[n] = sum_{k=0..3} r[n+k] - sum_{k=4..7} r[n+k],  n in 0..1152.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import CoreParams, RuntimeCsr
from .fixed_point import IntArray, clz_u, complex_mul18, sat_signed, sat_unsigned

# Quarter-wave NCO LUT: 1024 entries covering [0, pi/2], Q1.17 signed 18-bit (0.5 BRAM36)
_NCO_QUARTER = 1024
NCO_QWAVE_ROM: IntArray = np.array(
    [
        sat_signed(round(math.cos(2.0 * math.pi * i / (4 * _NCO_QUARTER)) * (1 << 17)), 18)
        for i in range(_NCO_QUARTER + 1)
    ],
    dtype=np.int64,
)

# 16-iteration CORDIC atan(2^-i) LUT in U28 phase units (2^28 == 2*pi)
_CORDIC_ITERS = 16
_CORDIC_ATAN_U28: tuple[int, ...] = tuple(
    round((math.atan(2.0 ** (-i)) / (2.0 * math.pi)) * (1 << 28)) for i in range(_CORDIC_ITERS)
)
_U28_MASK = (1 << 28) - 1
_U28_QUARTER = 1 << 26  # pi / 2
_U28_HALF = 1 << 27  # pi


@dataclass(frozen=True)
class Stage4Output:
    """Outputs passed from Stage 4 Pass 2 into Stage 5 sliding CRC-24 decoder."""

    coherent_r: IntArray  # 1,160 signed 18-bit (Q2.16) Pass-2 coherent real baseband samples
    manchester_m: IntArray  # 1,153 signed 21-bit (Q5.16) matched-filter outputs
    soft_llr_u16: IntArray  # 1,153 unsigned 16-bit reliability magnitudes (|m| >> 4)
    theta_mid_u28: int  # Extracted midpoint carrier phase in U28
    z_re_q12_16: int  # Centered 896-sample accumulator Re
    z_im_q12_16: int  # Centered 896-sample accumulator Im
    polished_nco_step_u28: int  # Equal to input step unless 2-half polish enabled
    polished_freq_q1_31: int  # Signed Q1.31 cycles/sample


def nco_exp_neg_j_vec(phases_u28: IntArray) -> tuple[IntArray, IntArray]:
    """Lookup exp(-j * 2*pi * phi / 2^28) = (cos, -sin) in Q1.17 from 1024x18 quarter-wave ROM."""
    # Use top 12 bits of U28 phase (with rounding of bit 15) -> 4096-point full circle
    idx12 = ((phases_u28 + (1 << 15)) >> 16) & 0xFFF
    q = idx12 >> 10  # quadrant 0..3
    r = idx12 & 0x3FF  # 0..1023
    rom = NCO_QWAVE_ROM

    cos_v = np.where(
        q == 0,
        rom[r],
        np.where(
            q == 1,
            -rom[_NCO_QUARTER - r],
            np.where(q == 2, -rom[r], rom[_NCO_QUARTER - r]),
        ),
    )
    sin_v = np.where(
        q == 0,
        rom[_NCO_QUARTER - r],
        np.where(
            q == 1,
            rom[r],
            np.where(q == 2, -rom[_NCO_QUARTER - r], -rom[r]),
        ),
    )
    return cos_v.astype(np.int64), (-sin_v).astype(np.int64)


def cordic_atan2_u28(z_re: int, z_im: int) -> int:
    """0-DSP CLZ-normalized 16-iteration CORDIC atan2(z_im, z_re) in U28 phase units [0, 2^28)."""
    xr = int(z_re)
    yi = int(z_im)
    if xr == 0 and yi == 0:
        return 0

    # CLZ-normalize max(|xr|, |yi|) so leading 1 sits at bit 14 (<= 32767, headroom for 1.647x gain)
    mag_max = max(abs(xr), abs(yi))
    lz = clz_u(mag_max, 28)
    msb = 27 - lz  # 0..27
    if msb > 14:
        sh = msb - 14
        x = xr >> sh
        y = yi >> sh
    elif msb < 14:
        sh = 14 - msb
        x = xr << sh
        y = yi << sh
    else:
        x = xr
        y = yi

    # Pre-rotate into right half-plane (x >= 0)
    if x < 0:
        if y >= 0:
            # Rotate by -pi/2: (x, y) -> (y, -x), add +pi/2 to angle
            x, y = y, -x
            angle = _U28_QUARTER
        else:
            # Rotate by +pi/2: (x, y) -> (-y, x), add -pi/2 to angle
            x, y = -y, x
            angle = -_U28_QUARTER
    else:
        angle = 0

    # 16 vectoring iterations driving y -> 0
    for i in range(_CORDIC_ITERS):
        if y >= 0:
            x_next = x + (y >> i)
            y_next = y - (x >> i)
            angle += _CORDIC_ATAN_U28[i]
        else:
            x_next = x - (y >> i)
            y_next = y + (x >> i)
            angle -= _CORDIC_ATAN_U28[i]
        x, y = x_next, y_next

    return angle & _U28_MASK


def _signed_u28_diff(a_u28: int, b_u28: int) -> int:
    """Wrap (a - b) in U28 into signed [-2^27, +2^27)."""
    d = (a_u28 - b_u28) & _U28_MASK
    if d >= _U28_HALF:
        d -= 1 << 28
    return d


class Stage4CoherentDemod:
    """Bit-accurate 2-pass Stage 4 coherent mixer, phase sync & Manchester matched filter."""

    def __init__(self, core: CoreParams, csr: RuntimeCsr) -> None:
        self.core = core
        self.csr = csr
        self._sample_idx = np.arange(core.stage4_samples, dtype=np.int64)

    def process_window(
        self,
        win_i: IntArray,
        win_q: IntArray,
        nco_step_u28: int,
        freq_q1_31: int,
    ) -> Stage4Output:
        """Execute Pass 1 (centered phase sync) and Pass 2 (coherent mix + Manchester MF)."""
        n = self.core.stage4_samples
        if len(win_i) != n or len(win_q) != n:
            raise ValueError(f"Stage 4 expects {n} samples, got {len(win_i)}")

        step = int(nco_step_u28) & _U28_MASK
        polished_freq = int(freq_q1_31)

        # ---- Pass 1: phi_0 = 0, mix all 1,160 samples, accumulate centered [128..1023] ----
        phases_p1 = (self._sample_idx * step) & _U28_MASK
        nco_re_1, nco_im_1 = nco_exp_neg_j_vec(phases_p1)
        # Q1.15 * Q1.17 >> 16 = Q2.16 (18-bit signed)
        s1_re, s1_im = complex_mul18(win_i, win_q, nco_re_1, nco_im_1, shift=16, out_bits=18)

        # Centered 896-sample accumulator (indices 128..1023 -> midpoint 575.5)
        z_re = int(np.sum(s1_re[128:1024], dtype=np.int64))
        z_im = int(np.sum(s1_im[128:1024], dtype=np.int64))
        theta_mid = cordic_atan2_u28(z_re, z_im)

        # Optional 2-half frequency polishing (Open Risk #3): split [128..575] & [576..1023]
        if self.csr.enable_2half_freq_polish:
            z1_re = int(np.sum(s1_re[128:576], dtype=np.int64))
            z1_im = int(np.sum(s1_im[128:576], dtype=np.int64))
            z2_re = int(np.sum(s1_re[576:1024], dtype=np.int64))
            z2_im = int(np.sum(s1_im[576:1024], dtype=np.int64))
            th1 = cordic_atan2_u28(z1_re, z1_im)
            th2 = cordic_atan2_u28(z2_re, z2_im)
            dth = _signed_u28_diff(th2, th1)
            # Phase advance over 448 samples -> residual NCO step adjustment
            # Clamp to +/- 0.5 sub-bin (~2.23 kHz) so low-SNR noise cannot runaway
            max_dstep = int(round((2232.0 / self.core.fs_hz) * (1 << 28)))
            d_step = int(round(dth / 448.0))
            d_step = max(-max_dstep, min(max_dstep, d_step))
            step = (step + d_step) & _U28_MASK
            polished_freq = sat_signed(polished_freq + (d_step << 3), 32)
            # Re-reference theta_mid to sample 0 under the new step:
            # phi_total(n) = n*step_old + theta_mid + (n - 575.5)*d_step
            #              = n*(step_old + d_step) + (theta_mid - 575.5*d_step)
            theta_mid = (theta_mid - int(round(575.5 * d_step))) & _U28_MASK

        # ---- Pass 2: Seed same NCO with phi_0 = +theta_mid -> exp(-j*(n*step + theta_mid)) ----
        phases_p2 = (theta_mid + self._sample_idx * step) & _U28_MASK
        nco_re_2, nco_im_2 = nco_exp_neg_j_vec(phases_p2)
        r_re, _ = complex_mul18(win_i, win_q, nco_re_2, nco_im_2, shift=16, out_bits=18)

        # ---- Multiplier-free Manchester Matched Filter ----
        # m[n] = sum_{k=0..3} r[n+k] - sum_{k=4..7} r[n+k], n = 0..1152 (exact 21-bit signed)
        csum = np.empty(n + 1, dtype=np.int64)
        csum[0] = 0
        np.cumsum(r_re, out=csum[1:])
        first_half = csum[4 : n - 3] - csum[0 : n - 7]  # length n - 7 = 1153
        second_half = csum[8 : n + 1] - csum[4 : n - 3]
        m_out = first_half - second_half  # exact Q5.16, max |m| <= 8 * 131071 = 1,048,568

        # 16-bit unsigned LLR magnitude (|m| >> 4 fits [0..65535] without saturation)
        llr_u16 = sat_unsigned(np.abs(m_out) >> 4, 16)

        return Stage4Output(
            coherent_r=r_re,
            manchester_m=m_out,
            soft_llr_u16=llr_u16,
            theta_mid_u28=theta_mid,
            z_re_q12_16=z_re,
            z_im_q12_16=z_im,
            polished_nco_step_u28=step,
            polished_freq_q1_31=polished_freq,
        )
