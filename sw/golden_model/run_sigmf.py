"""Multi-core chunked SigMF dataset runner for the fixed-point ADS-B golden model.

Supports both `ci16_le` (native 16-bit signed I/Q from USRP/AntSDR/bladeRF) and `cf32_le`
SigMF recordings using zero-copy `np.memmap` slicing across CPU cores with leading overlap
so no bursts spanning chunk boundaries are missed.

Usage:
    uv run python -m sw.golden_model.run_sigmf tests/datasets/madrid/recording.sigmf-meta
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import sigmf
from sigmf import sigmffile

from .config import CoreParams, ModelConfig, RuntimeCsr
from .fixed_point import quantize_adc, sat_signed
from .float_ref import FloatDecodedFrame, decode_float_reference
from .pipeline import AdsbRxGoldenModel
from .stage6a_framing import DecodedFrame, write_frames_jsonl


@dataclass(frozen=True)
class SigmfInfo:
    """Parsed SigMF metadata and physical data file geometry."""

    meta_path: Path
    data_path: Path
    datatype: str
    sample_rate_hz: float
    center_freq_hz: float
    total_samples: int


def inspect_sigmf(meta_path: Path) -> SigmfInfo:
    """Parse a `.sigmf-meta` file and return geometry without loading samples into RAM."""
    handle = sigmffile.fromfile(str(meta_path), skip_checksum=True)
    global_info = handle.get_global_info()
    datatype = str(global_info.get(sigmf.DATATYPE_KEY, ""))
    fs_hz = float(global_info.get(sigmf.SAMPLE_RATE_KEY, 8_000_000.0))
    captures = handle.get_captures()
    cf_hz = float(captures[0].get(sigmf.FREQUENCY_KEY, 1_090_000_000.0)) if captures else 1_090_000_000.0

    data_path = Path(handle.data_file)
    if not data_path.is_file():
        # Fall back to sibling .sigmf-data next to meta_path
        alt = meta_path.with_suffix(".sigmf-data")
        if alt.is_file():
            data_path = alt
        else:
            raise FileNotFoundError(f"SigMF data file not found: {data_path}")

    file_bytes = data_path.stat().st_size
    if datatype == "ci16_le":
        bytes_per_sample = 4
    elif datatype == "cf32_le":
        bytes_per_sample = 8
    else:
        raise ValueError(f"Unsupported SigMF datatype '{datatype}' (expected ci16_le or cf32_le)")

    return SigmfInfo(
        meta_path=meta_path,
        data_path=data_path,
        datatype=datatype,
        sample_rate_hz=fs_hz,
        center_freq_hz=cf_hz,
        total_samples=file_bytes // bytes_per_sample,
    )


def inspect_signal_levels(info: SigmfInfo, probe_samples: int = 262_144) -> dict[str, float]:
    """Quickly inspect amplitude/noise statistics on the leading segment of a SigMF file."""
    n = min(info.total_samples, probe_samples)
    if info.datatype == "ci16_le":
        mm = np.memmap(info.data_path, dtype="<i2", mode="r", shape=(info.total_samples, 2))
        seg = np.asarray(mm[:n], dtype=np.float64)
        re, im = seg[:, 0], seg[:, 1]
        # Robust quiet noise RMS via median(|I|)/0.6745 (immune to bursts)
        med_abs = float(np.median(np.abs(re)))
        quiet_sigma_axis = med_abs / 0.67448975
        quiet_dbfs = 10.0 * math.log10(max(1e-12, 2.0 * (quiet_sigma_axis / 32768.0) ** 2))
        peak_lsb = float(max(np.max(np.abs(re)), np.max(np.abs(im))))
        dc_i = float(np.median(re))
        dc_q = float(np.median(im))
        return {
            "probe_samples": float(n),
            "quiet_sigma_axis_lsb": quiet_sigma_axis,
            "quiet_noise_dbfs": quiet_dbfs,
            "peak_lsb": peak_lsb,
            "peak_dbfs": 20.0 * math.log10(max(1e-12, peak_lsb / 32768.0)),
            "median_dc_i_lsb": dc_i,
            "median_dc_q_lsb": dc_q,
        }

    mm_f = np.memmap(info.data_path, dtype="<c8", mode="r", shape=(info.total_samples,))
    seg_f = np.asarray(mm_f[:n], dtype=np.complex128)
    med_abs = float(np.median(np.abs(seg_f.real)))
    quiet_sigma_axis = med_abs / 0.67448975
    quiet_dbfs = 10.0 * math.log10(max(1e-12, 2.0 * (quiet_sigma_axis**2)))
    peak = float(np.max(np.abs(seg_f)))
    return {
        "probe_samples": float(n),
        "quiet_sigma_axis": quiet_sigma_axis,
        "quiet_noise_dbfs": quiet_dbfs,
        "peak_abs": peak,
        "peak_dbfs": 20.0 * math.log10(max(1e-12, peak)),
        "median_dc_i": float(np.median(seg_f.real)),
        "median_dc_q": float(np.median(seg_f.imag)),
    }


def _read_slice_q15(
    data_path: Path,
    datatype: str,
    total_samples: int,
    start: int,
    end: int,
    input_shift: int,
    adc_bits: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Read sample range [start, end) from memmap into Q1.15 int64 I/Q arrays."""
    if datatype == "ci16_le":
        mm = np.memmap(data_path, dtype="<i2", mode="r", shape=(total_samples, 2))
        raw = np.asarray(mm[start:end], dtype=np.int64)
        qi = raw[:, 0]
        qq = raw[:, 1]
        if input_shift > 0:
            qi = sat_signed(qi << input_shift, 16)
            qq = sat_signed(qq << input_shift, 16)
        elif input_shift < 0:
            qi = qi >> (-input_shift)
            qq = qq >> (-input_shift)
        else:
            qi = sat_signed(qi, 16)
            qq = sat_signed(qq, 16)
        return qi, qq

    mm_f = np.memmap(data_path, dtype="<c8", mode="r", shape=(total_samples,))
    seg = np.asarray(mm_f[start:end], dtype=np.complex128)
    if input_shift != 0:
        seg = seg * (2.0**input_shift)
    return quantize_adc(seg, adc_bits=adc_bits, align_msb=True)


def _process_sigmf_chunk(
    args: tuple[int, Path, str, int, int, int, int, int, ModelConfig, int, int, bool],
) -> tuple[int, list[DecodedFrame], int, int]:
    """Worker: decode one overlapped chunk [read_start, read_end) and keep frames in [keep_start, keep_end)."""
    (
        chunk_idx,
        data_path,
        datatype,
        total_samples,
        read_start,
        read_end,
        keep_start,
        keep_end,
        cfg,
        input_shift,
        adc_bits,
        use_float_ref,
    ) = args

    if use_float_ref:
        if datatype == "ci16_le":
            mm = np.memmap(data_path, dtype="<i2", mode="r", shape=(total_samples, 2))
            raw = np.asarray(mm[read_start:read_end], dtype=np.float64)
            iq_f = (raw[:, 0] + 1j * raw[:, 1]) / 32768.0
        else:
            mm_f = np.memmap(data_path, dtype="<c8", mode="r", shape=(total_samples,))
            iq_f = np.asarray(mm_f[read_start:read_end], dtype=np.complex128)
        fl_frames: list[FloatDecodedFrame] = decode_float_reference(
            iq_f,
            fs_hz=cfg.core.fs_hz,
            lo_offset_hz=cfg.csr.lo_offset_hz,
            det_snr_db=cfg.csr.det_snr_db,
            enable_2bit=cfg.csr.enable_2bit_crc,
            soft_gate_ratio=0.65 if cfg.csr.enable_soft_gate else None,
        )
        kept_fl: list[DecodedFrame] = []
        for fr in fl_frames:
            abs_toa = read_start + fr.toa_samples
            if keep_start <= abs_toa < keep_end:
                kept_fl.append(
                    DecodedFrame(
                        payload_112=fr.payload_112,
                        err_bits=fr.err_bits,
                        df=(fr.payload_112 >> 107) & 0x1F,
                        icao_hit=False,
                        shift_ambig=False,
                        iq_ovf=False,
                        trig_ovf=False,
                        toa_samples_uq48_16=int(round(abs_toa * 65536.0)),
                        freq_norm_q1_31=int(round((fr.freq_hz / cfg.core.fs_hz) * (1 << 31))),
                        cn0_dbhz_q8_8=int(round(fr.cn0_dbhz * 256.0)),
                        seq_num=0,
                        fs_hz=cfg.core.fs_hz,
                    )
                )
        return chunk_idx, kept_fl, 0, 0

    qi, qq = _read_slice_q15(
        data_path, datatype, total_samples, read_start, read_end, input_shift, adc_bits
    )
    model = AdsbRxGoldenModel(cfg)
    res = model.process_iq_q15(qi, qq)

    kept: list[DecodedFrame] = []
    offset_uq = read_start << 16
    for fr in res.frames:
        abs_toa = read_start + fr.toa_samples
        if keep_start <= abs_toa < keep_end:
            kept.append(
                DecodedFrame(
                    payload_112=fr.payload_112,
                    err_bits=fr.err_bits,
                    df=fr.df,
                    icao_hit=fr.icao_hit,
                    shift_ambig=fr.shift_ambig,
                    iq_ovf=fr.iq_ovf,
                    trig_ovf=fr.trig_ovf,
                    toa_samples_uq48_16=fr.toa_samples_uq48_16 + offset_uq,
                    freq_norm_q1_31=fr.freq_norm_q1_31,
                    cn0_dbhz_q8_8=fr.cn0_dbhz_q8_8,
                    seq_num=0,
                    fs_hz=fr.fs_hz,
                )
            )
    return chunk_idx, kept, res.stats.triggers_received, res.stats.dropped_stale


def run_sigmf_file(
    meta_path: Path,
    cfg: ModelConfig | None = None,
    max_seconds: float | None = None,
    chunk_seconds: float = 1.0,
    overlap_samples: int = 8_192,
    input_shift: int = 0,
    adc_bits: int = 12,
    workers: int | None = None,
    use_float_ref: bool = False,
    verbose: bool = False,
) -> tuple[list[DecodedFrame], dict[str, Any]]:
    """Decode a SigMF file in parallel chunks and return deduplicated frames + summary stats."""
    t0 = time.monotonic()
    info = inspect_sigmf(meta_path)
    model_cfg = cfg if cfg is not None else ModelConfig()

    total_n = info.total_samples
    if max_seconds is not None:
        total_n = min(total_n, int(round(max_seconds * info.sample_rate_hz)))
    total_n = (total_n // 128) * 128

    chunk_samples = max(16_384, (int(round(chunk_seconds * info.sample_rate_hz)) // 128) * 128)
    ov_lead = (overlap_samples // 128) * 128
    ov_tail = 2_048  # 256 us trailing margin so bursts near chunk end complete cleanly

    tasks = []
    pos = 0
    chunk_idx = 0
    while pos < total_n:
        keep_start = pos
        keep_end = min(total_n, pos + chunk_samples)
        read_start = max(0, keep_start - ov_lead)
        read_end = min(total_n, keep_end + ov_tail)
        # Align read_end - read_start to multiple of 128
        read_len = ((read_end - read_start) // 128) * 128
        read_end = read_start + read_len
        if read_len >= 2_048:
            tasks.append(
                (
                    chunk_idx,
                    info.data_path,
                    info.datatype,
                    info.total_samples,
                    read_start,
                    read_end,
                    keep_start,
                    keep_end,
                    model_cfg,
                    input_shift,
                    adc_bits,
                    use_float_ref,
                )
            )
            chunk_idx += 1
        pos = keep_end

    n_workers = workers if workers is not None else max(1, min(os.cpu_count() or 1, len(tasks)))
    all_frames: list[DecodedFrame] = []
    total_trigs = 0
    total_stale = 0

    if n_workers == 1 or len(tasks) == 1:
        for t in tasks:
            c_idx, frs, trigs, stale = _process_sigmf_chunk(t)
            all_frames.extend(frs)
            total_trigs += trigs
            total_stale += stale
            if verbose:
                print(f"  chunk {c_idx + 1}/{len(tasks)}: +{len(frs)} frames", flush=True)
    else:
        with ProcessPoolExecutor(max_workers=n_workers) as pool:
            futs = [pool.submit(_process_sigmf_chunk, t) for t in tasks]
            for done, fut in enumerate(as_completed(futs), start=1):
                c_idx, frs, trigs, stale = fut.result()
                all_frames.extend(frs)
                total_trigs += trigs
                total_stale += stale
                if verbose:
                    print(
                        f"  completed {done}/{len(tasks)} chunks (chunk #{c_idx}: +{len(frs)} frames)",
                        flush=True,
                    )

    # Sort globally by TOA and deduplicate across chunk boundaries (+-120 us)
    all_frames.sort(key=lambda f: f.toa_samples_uq48_16)
    dedup: list[DecodedFrame] = []
    for fr in all_frames:
        is_dup = False
        for prev in reversed(dedup[-8:]):
            dt = fr.toa_samples - prev.toa_samples
            if dt > 960.0:
                break
            if fr.payload_112 == prev.payload_112 or dt <= 128.0:
                is_dup = True
                break
        if not is_dup:
            dedup.append(
                DecodedFrame(
                    payload_112=fr.payload_112,
                    err_bits=fr.err_bits,
                    df=fr.df,
                    icao_hit=fr.icao_hit,
                    shift_ambig=fr.shift_ambig,
                    iq_ovf=fr.iq_ovf,
                    trig_ovf=fr.trig_ovf,
                    toa_samples_uq48_16=fr.toa_samples_uq48_16,
                    freq_norm_q1_31=fr.freq_norm_q1_31,
                    cn0_dbhz_q8_8=fr.cn0_dbhz_q8_8,
                    seq_num=len(dedup) & 0xFFFF,
                    fs_hz=fr.fs_hz,
                )
            )

    # Compute summary stats including Estévez's "probably good" metric (global ICAO multi-observation
    # filter on 2/3-bit corrected frames, matching doc/adsb_receiver_research.md §4)
    icao_counts: dict[str, int] = {}
    icao_verified: set[str] = set()
    err_hist = {0: 0, 1: 0, 2: 0, 3: 0}
    for fr in dedup:
        err_hist[fr.err_bits] = err_hist.get(fr.err_bits, 0) + 1
        icao = fr.icao_hex
        icao_counts[icao] = icao_counts.get(icao, 0) + 1
        if fr.err_bits <= 1:
            icao_verified.add(icao)

    # A frame is "probably good" if err_bits <= 1 OR its ICAO was seen >= 2 times / verified
    probably_good = [
        fr
        for fr in dedup
        if fr.err_bits <= 1 or fr.icao_hex in icao_verified or icao_counts[fr.icao_hex] >= 2
    ]
    suspicious_single_2bit = len(dedup) - len(probably_good)
    elapsed_s = time.monotonic() - t0

    cn0s = [fr.cn0_dbhz for fr in probably_good]
    freqs = [fr.freq_hz for fr in probably_good]
    stats: dict[str, Any] = {
        "meta_path": str(meta_path),
        "datatype": info.datatype,
        "duration_s": total_n / info.sample_rate_hz,
        "elapsed_s": round(elapsed_s, 2),
        "workers": n_workers,
        "mode": "float_ref" if use_float_ref else model_cfg.core.crc_mode,
        "enable_2half_freq_polish": model_cfg.csr.enable_2half_freq_polish,
        "triggers_received": total_trigs,
        "dropped_stale": total_stale,
        "total_decoded": len(dedup),
        "probably_good": len(probably_good),
        "suspicious_single_2bit": suspicious_single_2bit,
        "err_bits_hist": err_hist,
        "unique_icaos_all": len(icao_counts),
        "unique_icaos_verified": len(icao_verified),
        "cn0_min_dbhz": round(min(cn0s), 2) if cn0s else None,
        "cn0_median_dbhz": round(float(np.median(cn0s)), 2) if cn0s else None,
        "cn0_max_dbhz": round(max(cn0s), 2) if cn0s else None,
        "freq_p05_khz": round(float(np.percentile(freqs, 5)) / 1e3, 2) if freqs else None,
        "freq_p95_khz": round(float(np.percentile(freqs, 95)) / 1e3, 2) if freqs else None,
    }
    return dedup, stats


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run fixed-point ADS-B golden model on a SigMF file")
    parser.add_argument("meta", type=Path, help="Path to .sigmf-meta file")
    parser.add_argument("--max-seconds", type=float, default=None, help="Limit processing duration")
    parser.add_argument("--chunk-seconds", type=float, default=1.0, help="Chunk size per worker (s)")
    parser.add_argument("--workers", type=int, default=None, help="Parallel worker count")
    parser.add_argument("--input-shift", type=int, default=0, help="Left-shift bits for ci16_le input")
    parser.add_argument("--lo-offset-hz", type=float, default=0.0, help="Zero-IF LO offset (Hz)")
    parser.add_argument("--crc-mode", choices=["cuckoo_2slot", "chase_2_3"], default="cuckoo_2slot")
    parser.add_argument("--polish-2half", action="store_true", help="Enable 2-half frequency polishing")
    parser.add_argument("--no-dc-notch", action="store_true", help="Disable +-2-bin DC notch")
    parser.add_argument("--float-ref", action="store_true", help="Run unquantized float reference")
    parser.add_argument("--out-jsonl", type=Path, default=None, help="Write decoded frames.jsonl")
    parser.add_argument("--inspect-only", action="store_true", help="Only inspect SigMF levels & exit")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args(argv)

    info = inspect_sigmf(args.meta)
    levels = inspect_signal_levels(info)
    print(json.dumps({"sigmf_info": {**info.__dict__, "meta_path": str(info.meta_path), "data_path": str(info.data_path)}, "levels": levels}, indent=2))
    if args.inspect_only:
        return 0

    cfg = ModelConfig(
        core=CoreParams(crc_mode=args.crc_mode),
        csr=RuntimeCsr(
            lo_offset_hz=args.lo_offset_hz,
            enable_2half_freq_polish=args.polish_2half,
            enable_dc_notch=not args.no_dc_notch,
        ),
    )
    frames, stats = run_sigmf_file(
        args.meta,
        cfg=cfg,
        max_seconds=args.max_seconds,
        chunk_seconds=args.chunk_seconds,
        input_shift=args.input_shift,
        workers=args.workers,
        use_float_ref=args.float_ref,
        verbose=args.verbose,
    )
    print(json.dumps(stats, indent=2))
    if args.out_jsonl is not None:
        write_frames_jsonl(frames, args.out_jsonl)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
