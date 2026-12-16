"""Floating-point more1090-equivalent reference decoder for implementation-loss measurement.

Uses unquantized float64 arithmetic across the exact same coherent algorithm:
- 896-sample windows stepped by 128 samples, zero-padded to 1,792-pt FFT (`np.fft.fft`)
- Mode-S +-1.1 MHz masked 1D peak detection + median/ln(2) noise floor + |X| parabolic frequency
- Coherent frequency shift, centered-896 carrier phase sync, Manchester matched filter
- 256-offset blind CRC-24 decoding with 0/1/2-bit correction + DF17/DF18 structural check + TOA

Used to measure exact fixed-point implementation loss (Delta C/N0 target <= 0.15 dB) when external
Rust `more1090` binaries are not installed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .cuckoo_rom import (
    CRC24_C112,
    EMPTY_POS,
    crc24_lfsr_step,
    get_cuckoo_rom,
)
from .stage5_decoder import is_valid_df17_df18_structure


@dataclass(frozen=True)
class FloatDecodedFrame:
    """Reference floating-point decoded frame."""

    payload_112: int
    err_bits: int
    toa_samples: float
    freq_hz: float
    cn0_dbhz: float


def decode_float_reference(
    iq_cf64: NDArray[np.complexfloating],
    fs_hz: float = 8_000_000.0,
    lo_offset_hz: float = 0.0,
    det_snr_db: float = 11.0,
    enable_2bit: bool = True,
    soft_gate_ratio: float | None = 0.65,
) -> list[FloatDecodedFrame]:
    """Run unquantized float64 coherent ADS-B decoding on an 8 Msps IQ stream."""
    iq = np.asarray(iq_cf64, dtype=np.complex128)
    n_total = len(iq)
    if n_total < 896 + 256:
        return []

    n_zp = 1792
    df_bin = fs_hz / n_zp
    freqs = np.fft.fftfreq(n_zp, d=1.0 / fs_hz)
    modes_mask = np.abs(freqs - (-lo_offset_hz)) <= 1_100_000.0
    cfar_mask = np.abs(freqs) <= 3_000_000.0

    # Vectorized overlapped 896-sample -> 1792-pt ZP FFTs in chunks of 256 hops
    n_hops = (n_total - 896) // 128 + 1
    hop_peaks: list[tuple[int, int, float, float, float, float]] = []
    det_mult = 10.0 ** (det_snr_db / 10.0)
    pre_mult = 10.0 ** (7.5 / 10.0)

    win_starts = np.arange(n_hops) * 128
    noise_est = 0.0
    chunk = 256
    for c0 in range(0, n_hops, chunk):
        c1 = min(c0 + chunk, n_hops)
        # Build (c1-c0, 896) view without copying whole input
        seg_start = int(win_starts[c0])
        seg_end = int(win_starts[c1 - 1]) + 896
        windows = np.lib.stride_tricks.sliding_window_view(iq[seg_start:seg_end], 896)[::128]
        specs = np.fft.fft(windows, n=n_zp, axis=-1)
        pwrs = (specs.real**2) + (specs.imag**2)
        inst_noises = np.median(pwrs[:, cfar_mask], axis=-1) / math.log(2.0)
        masked_pwrs = np.where(modes_mask[None, :], pwrs, -1.0)
        k_maxs = np.argmax(masked_pwrs, axis=-1)

        for loc_i in range(c1 - c0):
            h = c0 + loc_i
            ws = int(win_starts[h])
            k_max = int(k_maxs[loc_i])
            p_0 = float(pwrs[loc_i, k_max])
            p_m = float(pwrs[loc_i, (k_max - 1) % n_zp])
            p_p = float(pwrs[loc_i, (k_max + 1) % n_zp])
            inst_n = float(inst_noises[loc_i])
            if h == 0:
                noise_est = inst_n
            elif p_0 <= noise_est * pre_mult or inst_n < noise_est:
                noise_est = 0.98 * noise_est + 0.02 * min(inst_n, 2.0 * noise_est)
            hop_peaks.append((ws, k_max, p_m, p_0, p_p, noise_est))

    rom = get_cuckoo_rom()
    frames: list[FloatDecodedFrame] = []
    recent: list[tuple[float, int]] = []
    mask112 = (1 << 112) - 1

    # 1D local maxima over time
    for h in range(1, n_hops - 1):
        ws, k_max, p_m, p_0, p_p, nf = hop_peaks[h]
        if p_0 <= nf * det_mult:
            continue
        if not (p_0 >= hop_peaks[h - 1][3] and p_0 > hop_peaks[h + 1][3]):
            continue

        start_s = ws - 128
        if start_s < 0 or start_s + 1160 > n_total:
            continue

        # Parabolic freq interp on |X| (low bias at 2x spacing)
        a, b, c = math.sqrt(max(0.0, p_m)), math.sqrt(max(0.0, p_0)), math.sqrt(max(0.0, p_p))
        denom = 2.0 * (a - 2.0 * b + c)
        delta = max(-0.5, min(0.5, (a - c) / denom)) if abs(denom) > 1e-18 else 0.0
        signed_k = k_max - n_zp if k_max >= n_zp // 2 else k_max
        f_hat = (signed_k + delta) * df_bin

        # Coherent mix + centered-896 carrier phase sync
        win = iq[start_s : start_s + 1160]
        idx = np.arange(1160, dtype=np.float64)
        mixed = win * np.exp(-1j * 2.0 * math.pi * (f_hat / fs_hz) * idx)
        theta = float(np.angle(np.sum(mixed[128:1024])))
        r = np.real(mixed * np.exp(-1j * theta))

        # Manchester matched filter
        csum = np.concatenate([[0.0], np.cumsum(r)])
        m_arr = (csum[4:1157] - csum[0:1153]) - (csum[8:1161] - csum[4:1157])
        abs_m = np.abs(m_arr)
        hard = (m_arr >= 0.0).astype(np.int64).tolist()

        # Sliding CRC-24 over 256 alignments [1..256]
        lfsr = [0] * 8
        sr112 = [0] * 8
        bit_cnt = [0] * 8
        matches: list[tuple[int, float, int, int]] = []

        for n in range(256 + 111 * 8 + 1):
            ph = n & 7
            b_in = hard[n]
            cnt = bit_cnt[ph]
            if cnt < 112:
                sr112[ph] = ((sr112[ph] << 1) | b_in) & mask112
                lfsr[ph] = crc24_lfsr_step(lfsr[ph], b_in)
                bit_cnt[ph] = cnt + 1
                if cnt + 1 < 112:
                    continue
                tau = n - 888
            else:
                b_out = (sr112[ph] >> 111) & 1
                sr112[ph] = ((sr112[ph] << 1) | b_in) & mask112
                nxt = crc24_lfsr_step(lfsr[ph], b_in)
                if b_out:
                    nxt ^= CRC24_C112
                lfsr[ph] = nxt
                tau = n - 888

            if tau < 1 or tau > 256:
                continue

            syn = lfsr[ph]
            payload = sr112[ph]
            if syn == 0:
                fixed, err_bits = payload, 0
            else:
                hit = rom.lookup(syn)
                if hit is None:
                    continue
                pos1, pos2 = hit
                if pos2 == EMPTY_POS:
                    fixed = payload ^ (1 << (111 - pos1))
                    err_bits = 1
                else:
                    if not enable_2bit:
                        continue
                    if soft_gate_ratio is not None:
                        sl = abs_m[tau : tau + 896 : 8]
                        thr = soft_gate_ratio * float(np.mean(sl))
                        if sl[pos1] >= thr or sl[pos2] >= thr:
                            continue
                    fixed = payload ^ (1 << (111 - pos1)) ^ (1 << (111 - pos2))
                    err_bits = 2

            ok, _, _ = is_valid_df17_df18_structure(fixed)
            if not ok:
                continue

            bits = np.unpackbits(np.frombuffer(fixed.to_bytes(14, "big"), dtype=np.uint8))
            signs = np.where(bits == 1, 1.0, -1.0)
            corr = float(np.sum(signs * m_arr[tau : tau + 896 : 8]))
            if corr <= 0.0:
                continue
            matches.append((err_bits, -corr, tau, fixed))

        if not matches:
            continue
        matches.sort(key=lambda x: (x[0], x[1]))
        err_bits, neg_corr, best_tau, best_payload = matches[0]
        r_0 = -neg_corr

        bits = np.unpackbits(np.frombuffer(best_payload.to_bytes(14, "big"), dtype=np.uint8))
        signs = np.where(bits == 1, 1.0, -1.0)
        r_m = float(np.sum(signs * m_arr[best_tau - 1 : best_tau - 1 + 896 : 8]))
        r_p = float(np.sum(signs * m_arr[best_tau + 1 : best_tau + 1 + 896 : 8]))
        denom_t = 2.0 * (r_m - 2.0 * r_0 + r_p)
        if denom_t < 0.0:
            delta_t = max(-0.5, min(0.5, (r_m - r_p) / denom_t))
            r_peak = r_0 - 0.25 * (r_m - r_p) * delta_t
        else:
            delta_t = 0.0
            r_peak = r_0

        toa = float(start_s + best_tau) + delta_t

        # Suppress duplicate within +-120 us
        if any(
            abs(toa - prev_t) <= 960.0 and (prev_p == best_payload or abs(toa - prev_t) <= 128.0)
            for prev_t, prev_p in recent
        ):
            continue
        recent.append((toa, best_payload))

        # C_avg/N0 from aligned coherent correlation vs unquantized FFT noise floor
        # In unquantized float: E[P_noise] = 896 * sigma^2, R_peak = 448 * A
        # C_avg / N0 = (R_peak^2 / (448 * sigma^2)) * (fs / 896) = (R_peak^2 / P_noise) * (fs / 448)
        cn0_lin = (r_peak * r_peak / max(1e-30, nf)) * (fs_hz / 448.0)
        cn0_dbhz = 10.0 * math.log10(max(1e-12, cn0_lin))

        frames.append(
            FloatDecodedFrame(
                payload_112=best_payload,
                err_bits=err_bits,
                toa_samples=toa,
                freq_hz=f_hat + lo_offset_hz,
                cn0_dbhz=cn0_dbhz,
            )
        )

    return frames
