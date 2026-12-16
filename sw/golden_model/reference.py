"""Quantitative pass/fail equivalence checker and optional Rust more1090 CLI adapter.

Implements the quantitative metrics from doc/tool_flow.md §5.3:
- Decode probability matching & sensitivity delta (Delta C/N0 <= 0.25 dB, target <= 0.15 dB)
- TOA RMSE and 95th/99th percentile error (ns)
- Carrier frequency 95th/99th percentile error (Hz)
- C/N0 mean bias and 95th percentile error (dB)
- Shift-duplicate detection (+-120 us)

Also provides an optional subprocess bridge to external Rust `more1090` / `more1090-simulator`
binaries if installed on PATH or configured via MORE1090_BIN / MORE1090_SIM_BIN.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np

from .synth import BurstSpec


class DecodedLike(Protocol):
    """Minimal common interface shared by DecodedFrame and FloatDecodedFrame."""

    @property
    def payload_112(self) -> int: ...

    @property
    def toa_samples(self) -> float: ...

    @property
    def freq_hz(self) -> float: ...

    @property
    def cn0_dbhz(self) -> float: ...


@dataclass(frozen=True)
class AccuracyMetrics:
    """Summary accuracy metrics against ground-truth BurstSpec list."""

    total_truth: int
    matched: int
    false_positives: int
    shift_duplicates: int
    decode_rate: float
    toa_rmse_ns: float
    toa_p95_ns: float
    toa_p99_ns: float
    freq_p95_hz: float
    freq_p99_hz: float
    cn0_bias_db: float
    cn0_p95_abs_db: float


def evaluate_against_truth(
    decoded: list[DecodedLike],
    truth: list[BurstSpec],
    fs_hz: float = 8_000_000.0,
    toa_match_window_samples: float = 160.0,
) -> AccuracyMetrics:
    """Match decoded frames to ground-truth BurstSpec list and compute §5.3 accuracy metrics."""
    used_truth: set[int] = set()
    toa_errs_ns: list[float] = []
    freq_errs_hz: list[float] = []
    cn0_errs_db: list[float] = []
    false_positives = 0
    shift_duplicates = 0

    ns_per_sample = 1e9 / fs_hz

    # Check shift duplicates within +-120 us (960 samples) of another emitted frame
    sorted_dec = sorted(decoded, key=lambda f: f.toa_samples)
    for i in range(1, len(sorted_dec)):
        dt = sorted_dec[i].toa_samples - sorted_dec[i - 1].toa_samples
        if dt <= 960.0 and sorted_dec[i].payload_112 == sorted_dec[i - 1].payload_112:
            shift_duplicates += 1

    for fr in decoded:
        best_idx: int | None = None
        best_dt = toa_match_window_samples
        for idx, gt in enumerate(truth):
            if idx in used_truth:
                continue
            dt = abs(fr.toa_samples - gt.toa_payload_samples)
            if dt <= best_dt and fr.payload_112 == gt.payload_112:
                best_dt = dt
                best_idx = idx

        if best_idx is None:
            # Check if it's a duplicate of an already-matched truth frame
            if any(
                abs(fr.toa_samples - truth[idx].toa_payload_samples) <= 960.0
                and fr.payload_112 == truth[idx].payload_112
                for idx in used_truth
            ):
                shift_duplicates += 1
            else:
                false_positives += 1
            continue

        used_truth.add(best_idx)
        gt = truth[best_idx]
        toa_errs_ns.append((fr.toa_samples - gt.toa_payload_samples) * ns_per_sample)
        freq_errs_hz.append(fr.freq_hz - gt.freq_hz)
        if gt.amplitude_override is None:
            cn0_errs_db.append(fr.cn0_dbhz - gt.cn0_avg_dbhz)

    n_matched = len(used_truth)
    n_truth = len(truth)
    decode_rate = (n_matched / n_truth) if n_truth > 0 else 1.0

    if toa_errs_ns:
        t_arr = np.abs(np.array(toa_errs_ns, dtype=np.float64))
        toa_rmse = float(np.sqrt(np.mean(t_arr**2)))
        toa_p95 = float(np.percentile(t_arr, 95))
        toa_p99 = float(np.percentile(t_arr, 99))
    else:
        toa_rmse = toa_p95 = toa_p99 = float("nan")

    if freq_errs_hz:
        f_arr = np.abs(np.array(freq_errs_hz, dtype=np.float64))
        freq_p95 = float(np.percentile(f_arr, 95))
        freq_p99 = float(np.percentile(f_arr, 99))
    else:
        freq_p95 = freq_p99 = float("nan")

    if cn0_errs_db:
        c_arr = np.array(cn0_errs_db, dtype=np.float64)
        cn0_bias = float(np.mean(c_arr))
        cn0_p95 = float(np.percentile(np.abs(c_arr), 95))
    else:
        cn0_bias = cn0_p95 = float("nan")

    return AccuracyMetrics(
        total_truth=n_truth,
        matched=n_matched,
        false_positives=false_positives,
        shift_duplicates=shift_duplicates,
        decode_rate=decode_rate,
        toa_rmse_ns=toa_rmse,
        toa_p95_ns=toa_p95,
        toa_p99_ns=toa_p99,
        freq_p95_hz=freq_p95,
        freq_p99_hz=freq_p99,
        cn0_bias_db=cn0_bias,
        cn0_p95_abs_db=cn0_p95,
    )


@dataclass(frozen=True)
class RefComparisonMetrics:
    """Direct fixed-point vs floating-point reference equivalence metrics (doc/tool_flow.md §5.3)."""

    common_frames: int
    toa_diff_p95_ns: float
    toa_diff_p99_ns: float
    freq_diff_p95_hz: float
    freq_diff_p99_hz: float
    cn0_diff_bias_db: float
    cn0_diff_p95_db: float


def compare_against_reference(
    dut_frames: list[DecodedLike],
    ref_frames: list[DecodedLike],
    fs_hz: float = 8_000_000.0,
    toa_match_window_samples: float = 160.0,
) -> RefComparisonMetrics:
    """Compare DUT (fixed-point) decoded frames directly against floating-point reference frames."""
    used_ref: set[int] = set()
    toa_diffs_ns: list[float] = []
    freq_diffs_hz: list[float] = []
    cn0_diffs_db: list[float] = []
    ns_per_sample = 1e9 / fs_hz

    for d in dut_frames:
        best_idx: int | None = None
        best_dt = toa_match_window_samples
        for idx, r in enumerate(ref_frames):
            if idx in used_ref:
                continue
            dt = abs(d.toa_samples - r.toa_samples)
            if dt <= best_dt and d.payload_112 == r.payload_112:
                best_dt = dt
                best_idx = idx
        if best_idx is None:
            continue
        used_ref.add(best_idx)
        r = ref_frames[best_idx]
        toa_diffs_ns.append(abs(d.toa_samples - r.toa_samples) * ns_per_sample)
        freq_diffs_hz.append(abs(d.freq_hz - r.freq_hz))
        cn0_diffs_db.append(d.cn0_dbhz - r.cn0_dbhz)

    if not toa_diffs_ns:
        nan = float("nan")
        return RefComparisonMetrics(0, nan, nan, nan, nan, nan, nan)

    t_arr = np.array(toa_diffs_ns, dtype=np.float64)
    f_arr = np.array(freq_diffs_hz, dtype=np.float64)
    c_arr = np.array(cn0_diffs_db, dtype=np.float64)
    return RefComparisonMetrics(
        common_frames=len(toa_diffs_ns),
        toa_diff_p95_ns=float(np.percentile(t_arr, 95)),
        toa_diff_p99_ns=float(np.percentile(t_arr, 99)),
        freq_diff_p95_hz=float(np.percentile(f_arr, 95)),
        freq_diff_p99_hz=float(np.percentile(f_arr, 99)),
        cn0_diff_bias_db=float(np.mean(c_arr)),
        cn0_diff_p95_db=float(np.percentile(np.abs(c_arr), 95)),
    )


def interpolate_cn0_at_rate(
    cn0_grid: list[float],
    rates: list[float],
    target_rate: float,
) -> float:
    """Linearly interpolate the C/N0 (dB-Hz) where decode probability crosses `target_rate`."""
    for i in range(len(cn0_grid) - 1):
        r0, r1 = rates[i], rates[i + 1]
        if (r0 <= target_rate <= r1) or (r1 <= target_rate <= r0):
            if abs(r1 - r0) < 1e-12:
                return cn0_grid[i]
            frac = (target_rate - r0) / (r1 - r0)
            return cn0_grid[i] + frac * (cn0_grid[i + 1] - cn0_grid[i])
    return float("nan")


# ---- Optional External Rust more1090 CLI Bridge ----

_AVR_RE = re.compile(r"\*([0-9a-fA-F]{28});")


def find_more1090_binary() -> Path | None:
    """Locate external Rust `more1090` binary if installed (MORE1090_BIN env var or PATH)."""
    env_bin = os.environ.get("MORE1090_BIN")
    if env_bin and Path(env_bin).is_file():
        return Path(env_bin)
    found = shutil.which("more1090")
    return Path(found) if found else None


def run_external_more1090_avr(sigmf_meta_path: Path) -> list[int]:
    """Run external `more1090` on a SigMF file and return decoded 112-bit payloads."""
    binary = find_more1090_binary()
    if binary is None:
        raise FileNotFoundError("External `more1090` binary not found on PATH or MORE1090_BIN")
    proc = subprocess.run(
        [str(binary), "--sigmf", str(sigmf_meta_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    return [int(m.group(1), 16) for m in _AVR_RE.finditer(proc.stdout)]
