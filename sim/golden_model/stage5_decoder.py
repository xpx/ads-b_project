"""Stage 5: Overlapped Sliding CRC-24, Selectable Cuckoo / Soft-Chase Corrector, ICAO & TOA.

Implements doc/fpga_architecture.md §2 & doc/tool_flow.md §5.1:
- Incremental 1-bit sliding CRC-24 across all 8 clock phases (256 symmetric alignments tau in [1..256]).
- Compile-time selectable CrcCorrector:
  1. `cuckoo_2slot` (default): 1-cycle 2-slot Cuckoo ROM + scale-invariant soft-magnitude gating.
  2. `chase_2_3` (optional): 1-bit reverse ROM + top-K LRB flipping up to 3-bit correction.
- DF17/DF18 structural field validator + 1,024-entry active ICAO cache.
- Best-candidate arbitration (min err_bits, max coherent correlation R(tau)), shift-duplicate
  suppression (+-120 us), parabolic subsample TOA interpolation (UQ48.16), and PWL log2 C/N0 (Q8.8).
"""

from __future__ import annotations

import math
from collections import OrderedDict
from dataclasses import dataclass

import numpy as np

from .config import CoreParams, RuntimeCsr
from .cuckoo_rom import (
    CRC24_C112,
    EMPTY_POS,
    ONE_BIT_SYNDROME_MAP,
    SINGLE_BIT_SYNDROMES,
    Cuckoo2SlotRom,
    crc24_lfsr_step,
    get_cuckoo_rom,
)
from .fixed_point import IntArray, log2_q8_8_to_db_q8_8, pwl_log2_q8_8, sat_signed
from .stage2_detector import DetectionTrigger
from .stage4_demod import Stage4Output

# Valid ADS-B Extended Squitter Type Codes (ICAO Annex 10 / DO-260B)
_VALID_ADSB_TCS: frozenset[int] = frozenset(
    list(range(1, 23)) + [28, 29, 31]
)
_VALID_DF18_CFS: frozenset[int] = frozenset({0, 1, 2, 5, 6})


@dataclass(frozen=True)
class DecodedCandidate:
    """Validated Mode-S DF17/DF18 frame ready for Stage 6a serialization."""

    payload_112: int
    df: int
    icao: int
    err_bits: int
    icao_hit: bool
    shift_ambig: bool
    toa_samples_uq48_16: int
    freq_norm_q1_31: int
    cn0_dbhz_q8_8: int
    corr_peak: int
    tau_offset: int


def is_valid_df17_df18_structure(payload_112: int) -> tuple[bool, int, int]:
    """Validate Mode-S Extended Squitter DF17/DF18 header & structural fields.

    Returns (is_valid, df, icao).
    """
    df = (payload_112 >> 107) & 0x1F
    if df not in (17, 18):
        return False, df, 0

    ca_cf = (payload_112 >> 104) & 0x07
    if df == 18 and ca_cf not in _VALID_DF18_CFS:
        return False, df, 0

    icao = (payload_112 >> 80) & 0xFFFFFF
    if icao in (0x000000, 0xFFFFFF):
        return False, df, icao

    me = (payload_112 >> 24) & ((1 << 56) - 1)
    if me == 0:
        return False, df, icao

    tc = (me >> 51) & 0x1F
    if tc not in _VALID_ADSB_TCS:
        return False, df, icao

    return True, df, icao


def _flip_bit_112(payload: int, pos: int) -> int:
    return payload ^ (1 << (111 - pos))


class ActiveIcaoCache:
    """1,024-entry LRU active ICAO address cache populated by verified 0/1-bit frames."""

    def __init__(self, max_entries: int = 1024) -> None:
        self.max_entries = max_entries
        self._cache: OrderedDict[int, int] = OrderedDict()

    def reset(self) -> None:
        self._cache.clear()

    def contains(self, icao: int) -> bool:
        return icao in self._cache

    def record(self, icao: int, sample_cnt: int) -> None:
        if icao in self._cache:
            self._cache.move_to_end(icao)
            self._cache[icao] = sample_cnt
        else:
            if len(self._cache) >= self.max_entries:
                self._cache.popitem(last=False)
            self._cache[icao] = sample_cnt


class Stage5Decoder:
    """Bit-accurate Stage 5 sliding CRC-24, selectable Cuckoo/Chase corrector & validation."""

    def __init__(self, core: CoreParams, csr: RuntimeCsr) -> None:
        self.core = core
        self.csr = csr
        self.cuckoo_rom: Cuckoo2SlotRom = get_cuckoo_rom()
        self.icao_cache = ActiveIcaoCache(core.icao_cache_size)
        # Recent emissions for +-120 us shift/multi-trigger duplicate suppression: (toa_int, payload)
        self._recent_emissions: list[tuple[int, int]] = []

        # Precompute exact C_avg/N0 calibration offset in dB Q8.8:
        # K_cal = 10 * log10((7 * f_s) / (16 * 2^(2*s) * 896^2))
        s = core.combine_mag_shift
        k_cal_db = 10.0 * math.log10(
            (7.0 * core.fs_hz) / (16.0 * (1 << (2 * s)) * (core.payload_samples**2))
        )
        self._cn0_cal_q8_8 = int(round(k_cal_db * 256.0))

    def reset(self) -> None:
        self.icao_cache.reset()
        self._recent_emissions.clear()

    def _correct_syndrome_cuckoo(
        self,
        payload: int,
        syndrome: int,
        llr_112: IntArray,
        sum_llr: int,
    ) -> tuple[int, int] | None:
        """Default 2-slot Soft-Gated Cuckoo ROM corrector -> (corrected_payload, err_bits) or None."""
        if syndrome == 0:
            return payload, 0

        hit = self.cuckoo_rom.lookup(syndrome)
        if hit is None:
            return None
        pos1, pos2 = hit

        if pos2 == EMPTY_POS:
            if not self.csr.enable_1bit_crc:
                return None
            return _flip_bit_112(payload, pos1), 1

        if not self.csr.enable_2bit_crc:
            return None

        if self.csr.enable_soft_gate:
            # Scale-invariant multiplier-free gate:
            # mean_approx = sum_llr >> 7 (~0.875 * mean)
            # require (llr[pos] << 7) < soft_gate_coeff * mean_approx
            mean_approx = sum_llr >> 7
            thresh_x128 = self.csr.soft_gate_coeff * mean_approx
            if (int(llr_112[pos1]) << 7) >= thresh_x128 or (
                int(llr_112[pos2]) << 7
            ) >= thresh_x128:
                return None

        fixed = _flip_bit_112(_flip_bit_112(payload, pos1), pos2)
        return fixed, 2

    def _correct_syndrome_chase(
        self,
        payload: int,
        syndrome: int,
        llr_112: IntArray,
        sum_llr: int,
    ) -> tuple[int, int] | None:
        """Optional Dual-Lookup Soft Chase-2/3 corrector using 1-bit reverse ROM + top-K LRBs."""
        if syndrome == 0:
            return payload, 0

        # 1-bit exact fast path
        p1 = ONE_BIT_SYNDROME_MAP.get(syndrome)
        if p1 is not None:
            if not self.csr.enable_1bit_crc:
                return None
            return _flip_bit_112(payload, p1), 1

        if not self.csr.enable_2bit_crc:
            return None

        # Find top-K least reliable bit positions
        k = min(self.core.chase_max_lrb, 112)
        lrb_pos = np.argpartition(llr_112, k)[:k]
        # Sort LRBs from least reliable to most reliable so best reliability wins
        lrb_sorted = [int(i) for i in lrb_pos[np.argsort(llr_112[lrb_pos])]]

        # 2-bit Chase: flip 1 LRB i, lookup remaining 1-bit syndrome in reverse ROM
        best_2: tuple[int, int, int] | None = None  # (llr_sum, i, j)
        for i in lrb_sorted:
            rem = syndrome ^ SINGLE_BIT_SYNDROMES[i]
            j = ONE_BIT_SYNDROME_MAP.get(rem)
            if j is not None and j != i:
                if self.csr.enable_soft_gate:
                    mean_approx = sum_llr >> 7
                    thresh_x128 = self.csr.soft_gate_coeff * mean_approx
                    if (int(llr_112[i]) << 7) >= thresh_x128 or (
                        int(llr_112[j]) << 7
                    ) >= thresh_x128:
                        continue
                cost = int(llr_112[i]) + int(llr_112[j])
                if best_2 is None or cost < best_2[0]:
                    best_2 = (cost, i, j)

        if best_2 is not None:
            _, i, j = best_2
            return _flip_bit_112(_flip_bit_112(payload, i), j), 2

        # 3-bit Chase: flip pair (i, j) from LRBs, lookup 3rd bit in 1-bit reverse ROM
        if self.core.chase_max_errors >= 3:
            mean_approx = sum_llr >> 7
            thresh_x128 = self.csr.soft_gate_coeff * mean_approx
            best_3: tuple[int, int, int, int] | None = None
            for idx_a in range(len(lrb_sorted)):
                ia = lrb_sorted[idx_a]
                if self.csr.enable_soft_gate and (int(llr_112[ia]) << 7) >= thresh_x128:
                    continue
                sa = syndrome ^ SINGLE_BIT_SYNDROMES[ia]
                for idx_b in range(idx_a + 1, len(lrb_sorted)):
                    ib = lrb_sorted[idx_b]
                    if self.csr.enable_soft_gate and (int(llr_112[ib]) << 7) >= thresh_x128:
                        continue
                    rem = sa ^ SINGLE_BIT_SYNDROMES[ib]
                    ic = ONE_BIT_SYNDROME_MAP.get(rem)
                    if ic is not None and ic != ia and ic != ib:
                        if self.csr.enable_soft_gate and (int(llr_112[ic]) << 7) >= thresh_x128:
                            continue
                        cost = int(llr_112[ia]) + int(llr_112[ib]) + int(llr_112[ic])
                        if best_3 is None or cost < best_3[0]:
                            best_3 = (cost, ia, ib, ic)
            if best_3 is not None:
                _, ia, ib, ic = best_3
                fixed = _flip_bit_112(_flip_bit_112(_flip_bit_112(payload, ia), ib), ic)
                return fixed, 3

        return None

    @staticmethod
    def _coherent_corr(m_arr: IntArray, tau: int, payload_112: int) -> int:
        """Compute 0-mult coherent correlation R(tau) = sum_{i=0..111} d_i * m[tau + 8*i]."""
        samples = m_arr[tau : tau + 112 * 8 : 8]
        # Build sign vector (+1 for bit 1, -1 for bit 0)
        # Fast bit extraction via byte unpacking of 14 big-endian bytes
        bits = np.unpackbits(np.frombuffer(payload_112.to_bytes(14, "big"), dtype=np.uint8))
        signs = np.where(bits == 1, 1, -1).astype(np.int64)
        return int(np.sum(signs * samples, dtype=np.int64))

    def _estimate_cn0_q8_8(self, r_peak: int, noise_floor_u36: int) -> int:
        """Estimate total average burst C_avg/N0 in signed Q8.8 dB-Hz via hardware PWL log2."""
        r_abs = max(1, abs(int(r_peak)))
        r_sq = r_abs * r_abs
        nf = max(1, int(noise_floor_u36))
        log2_diff = pwl_log2_q8_8(r_sq) - pwl_log2_q8_8(nf)
        snr_db_q8_8 = log2_q8_8_to_db_q8_8(log2_diff)
        return sat_signed(snr_db_q8_8 + self._cn0_cal_q8_8, 16)

    def _is_duplicate_recent(self, toa_int: int, payload_112: int) -> bool:
        """Suppress shift-duplicate / multi-trigger re-emissions within +-120 us."""
        win = self.csr.dup_suppress_samples
        # Prune entries older than 4*win
        cutoff = toa_int - 4 * win
        self._recent_emissions = [e for e in self._recent_emissions if e[0] >= cutoff]
        for prev_toa, prev_payload in self._recent_emissions:
            if abs(toa_int - prev_toa) <= win and (
                prev_payload == payload_112 or abs(toa_int - prev_toa) <= 128
            ):
                return True
        return False

    def decode_candidate(
        self,
        trig: DetectionTrigger,
        s4: Stage4Output,
    ) -> DecodedCandidate | None:
        """Run incremental 1-bit sliding CRC-24 over 256 alignments [1..256] and select best frame."""
        m_arr = s4.manchester_m
        llr_arr = s4.soft_llr_u16
        hard_bits = (m_arr >= 0).astype(np.int64)

        mask112 = (1 << 112) - 1
        use_chase = self.core.crc_mode == "chase_2_3"

        # Per-phase hardware state: 24-bit LFSR, 112-bit shift register, sliding sum of 112 LLRs
        lfsr = [0] * 8
        sr112 = [0] * 8
        sum_llr = [0] * 8
        bit_cnt = [0] * 8

        # Collect valid candidates: (err_bits, -corr, tau, payload, df, icao, icao_hit)
        valid_matches: list[tuple[int, int, int, int, int, int, bool]] = []

        # Stream sample-by-sample exactly as Stage 4 Pass 2 feeds Stage 5 (n = 0..1144 covers tau=1..256)
        max_n = 256 + 111 * 8  # 1144 (tau = n - 888 reaches 256)
        hard_list = hard_bits.tolist()
        llr_list = llr_arr.tolist()

        for n in range(max_n + 1):
            ph = n & 7
            b_in = hard_list[n]
            l_in = llr_list[n]
            cnt = bit_cnt[ph]

            if cnt < 112:
                sr112[ph] = ((sr112[ph] << 1) | b_in) & mask112
                lfsr[ph] = crc24_lfsr_step(lfsr[ph], b_in)
                sum_llr[ph] += l_in
                bit_cnt[ph] = cnt + 1
                if cnt + 1 < 112:
                    continue
                tau = n - 888  # = ph (0..7)
            else:
                b_out = (sr112[ph] >> 111) & 1
                sr112[ph] = ((sr112[ph] << 1) | b_in) & mask112
                nxt = crc24_lfsr_step(lfsr[ph], b_in)
                if b_out:
                    nxt ^= CRC24_C112
                lfsr[ph] = nxt
                tau = n - 888
                # Subtract outgoing LLR (112 bits earlier = n - 896)
                sum_llr[ph] += l_in - llr_list[n - 896]

            # Evaluate symmetric 256 alignments tau in [1..256] (guarantees +-1 TOA neighbors)
            if tau < 1 or tau > 256:
                continue

            payload_raw = sr112[ph]
            syn = lfsr[ph]

            # Fast reject if syn != 0 and neither 1-bit nor 2-bit enabled
            if syn != 0 and not (self.csr.enable_1bit_crc or self.csr.enable_2bit_crc):
                continue

            # Extract 112 LLR slice only when needed (syn == 0 bypasses LLR slice!)
            if syn == 0:
                res = (payload_raw, 0)
            else:
                llr_slice = llr_arr[tau : tau + 896 : 8]
                if use_chase:
                    res = self._correct_syndrome_chase(payload_raw, syn, llr_slice, sum_llr[ph])
                else:
                    res = self._correct_syndrome_cuckoo(payload_raw, syn, llr_slice, sum_llr[ph])

            if res is None:
                continue

            fixed_payload, err_bits = res
            ok, df, icao = is_valid_df17_df18_structure(fixed_payload)
            if not ok:
                continue

            icao_hit = self.icao_cache.contains(icao) if self.csr.enable_icao_cache else False
            if (
                err_bits >= 2
                and self.csr.enable_icao_cache
                and self.csr.require_icao_hit_for_2bit
                and not icao_hit
            ):
                continue

            corr = self._coherent_corr(m_arr, tau, fixed_payload)
            # Must correlate positively with the coherent carrier sign
            if corr <= 0:
                continue

            valid_matches.append((err_bits, -corr, tau, fixed_payload, df, icao, icao_hit))

        if not valid_matches:
            return None

        # Arbitrate: fewest corrected bits first, then highest coherent correlation R(tau)
        valid_matches.sort(key=lambda item: (item[0], item[1]))
        err_bits, neg_corr, best_tau, best_payload, best_df, best_icao, best_icao_hit = (
            valid_matches[0]
        )
        r_0 = -neg_corr
        shift_ambig = len({m[3] for m in valid_matches}) > 1

        # Subsample TOA parabolic interpolation on R(tau-1), R(tau), R(tau+1)
        r_m = self._coherent_corr(m_arr, best_tau - 1, best_payload)
        r_p = self._coherent_corr(m_arr, best_tau + 1, best_payload)
        denom = 2 * (r_m - 2 * r_0 + r_p)
        if denom < 0:
            delta_toa = (r_m - r_p) / denom
            delta_toa = max(-0.5, min(0.5, delta_toa))
            # Parabolic peak amplitude compensates fractional-TOA triangle roll-off
            r_peak = int(round(r_0 - 0.25 * (r_m - r_p) * delta_toa))
        else:
            delta_toa = 0.0
            r_peak = r_0

        # Hardware UQ48.16 TOA (exact integer sample + 16-bit fractional sample)
        toa_int_sample = trig.start_sample_cnt + best_tau
        toa_uq48_16 = (toa_int_sample << 16) + int(round(delta_toa * 65536.0))
        if toa_uq48_16 < 0:
            toa_uq48_16 = 0

        # Suppress shift-duplicates / multi-trigger re-emissions within +-120 us
        if self._is_duplicate_recent(toa_int_sample, best_payload):
            return None
        self._recent_emissions.append((toa_int_sample, best_payload))

        # Update active ICAO cache on verified 0/1-bit frames
        if self.csr.enable_icao_cache and err_bits <= 1:
            self.icao_cache.record(best_icao, toa_int_sample)

        # Estimate C_avg/N0 in Q8.8 dB-Hz from aligned 896-sample coherent carrier sum S_dc(tau)
        # (invariant to RX filter pulse shaping and fractional TOA; identical 896*A scale as R_peak)
        if len(s4.coherent_r) >= best_tau + 896:
            s_dc = int(np.sum(s4.coherent_r[best_tau : best_tau + 896], dtype=np.int64))
            cn0_q8_8 = self._estimate_cn0_q8_8(s_dc, trig.noise_floor_u36)
        else:
            cn0_q8_8 = self._estimate_cn0_q8_8(r_peak, trig.noise_floor_u36)

        # Add back LO offset to reported frequency if Zero-IF offset is configured
        freq_out_q1_31 = s4.polished_freq_q1_31
        if self.csr.lo_offset_hz != 0.0:
            lo_q1_31 = int(round((self.csr.lo_offset_hz / self.core.fs_hz) * (1 << 31)))
            freq_out_q1_31 = sat_signed(freq_out_q1_31 + lo_q1_31, 32)

        return DecodedCandidate(
            payload_112=best_payload,
            df=best_df,
            icao=best_icao,
            err_bits=err_bits,
            icao_hit=best_icao_hit,
            shift_ambig=shift_ambig,
            toa_samples_uq48_16=toa_uq48_16,
            freq_norm_q1_31=freq_out_q1_31,
            cn0_dbhz_q8_8=cn0_q8_8,
            corr_peak=r_peak,
            tau_offset=best_tau,
        )
