"""Tier 3 RTL Verification: Non-tracing -O3 C++ Verilator Monte Carlo, 1.0s AWGN & 20s Madrid SigMF.

Parallelizes Verilator simulations across all CPU cores to validate AdsbRxCore RTL directly
against every quantitative pass/fail criterion in doc/tool_flow.md §5.3:
1. Sensitivity curve (C_avg/N0 = 63..74 dB-Hz, 200 frames/pt) vs float ref & Python golden model.
2. 1.0 s pure AWGN (8,000,000 samples) false-positive audit (0/1-bit & soft-gated 2-bit).
3. Full 20.0 s real-world Madrid 1090 MHz 8 Msps SigMF capture (~160M samples) vs
   madrid_cuckoo_v1.jsonl & madrid_float_ref.jsonl.
"""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from sim.golden_model.config import ModelConfig, RuntimeCsr
from sim.golden_model.fixed_point import quantize_adc
from sim.golden_model.float_ref import decode_float_reference
from sim.golden_model.pipeline import AdsbRxGoldenModel
from sim.golden_model.reference import (
    AccuracyMetrics,
    RefComparisonMetrics,
    compare_against_reference,
    evaluate_against_truth,
    interpolate_cn0_at_rate,
)
from sim.golden_model.stage6a_framing import DecodedFrame
from sim.golden_model.synth import (
    BurstSpec,
    generate_awgn,
    make_valid_df17_payload,
    synthesize_modes_burst,
)

pytestmark = pytest.mark.rtl_montecarlo

REPO_ROOT = Path(__file__).resolve().parents[3]
HARNESS_DIR = REPO_ROOT / "sim" / "verilator_harness"
HARNESS_BIN = HARNESS_DIR / "build" / "adsb_verilator_sim"
RTL_GEN_DIR = REPO_ROOT / "rtl" / "generated"
MADRID_DIR = REPO_ROOT / "sim" / "datasets" / "madrid_1090"
MADRID_DATA = MADRID_DIR / "ADS-B_8Msps_2026-08-27T08:36:39.sigmf-data"
MADRID_GM_JSONL = MADRID_DIR / "madrid_cuckoo_v1.jsonl"
MADRID_FL_JSONL = MADRID_DIR / "madrid_float_ref.jsonl"

_MAX_WORKERS = max(1, min(os.cpu_count() or 1, 16))


def _ensure_harness_built() -> Path:
    if not HARNESS_BIN.exists():
        subprocess.run(["make", "-C", str(HARNESS_DIR), "release"], check=True)
    return HARNESS_BIN


def _load_jsonl_frames(path: Path, toa_offset_samples: int = 0) -> list[DecodedFrame]:
    frames: list[DecodedFrame] = []
    if not path.exists():
        return frames
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            d = json.loads(line)
            toa_uq = int(d["toa_uq48_16"]) + (toa_offset_samples << 16)
            frames.append(
                DecodedFrame(
                    payload_112=int(d["payload"], 16),
                    err_bits=int(d["err_bits"]),
                    df=int(d["df"]),
                    icao_hit=bool(d.get("icao_hit", False)),
                    shift_ambig=bool(d.get("shift_ambig", False)),
                    iq_ovf=False,
                    trig_ovf=False,
                    toa_samples_uq48_16=toa_uq,
                    freq_norm_q1_31=int(d["freq_q1_31"]),
                    cn0_dbhz_q8_8=int(d["cn0_q8_8"]),
                    seq_num=int(d.get("seq", 0)),
                )
            )
    return frames


def _run_harness_on_cs16(
    iq_i: np.ndarray,
    iq_q: np.ndarray,
    extra_args: list[str] | None = None,
) -> tuple[list[DecodedFrame], dict[str, Any]]:
    """Write cs16 temp file, execute -O3 adsb_verilator_sim, return decoded frames & stats."""
    with tempfile.TemporaryDirectory(prefix="adsb_rtl_mc_") as tmp:
        tmp_p = Path(tmp)
        in_file = tmp_p / "in.cs16"
        out_jsonl = tmp_p / "frames.jsonl"
        out_stats = tmp_p / "stats.json"

        interleaved = np.empty(2 * len(iq_i), dtype="<i2")
        interleaved[0::2] = iq_i.astype("<i2")
        interleaved[1::2] = iq_q.astype("<i2")
        interleaved.tofile(in_file)

        cmd = [
            str(HARNESS_BIN),
            "--input",
            str(in_file),
            "--format",
            "cs16",
            "--rom-dir",
            str(RTL_GEN_DIR),
            "--out-jsonl",
            str(out_jsonl),
            "--out-stats",
            str(out_stats),
        ]
        if extra_args:
            cmd.extend(extra_args)

        subprocess.run(cmd, check=True)
        frames = _load_jsonl_frames(out_jsonl)
        stats = json.loads(out_stats.read_text(encoding="utf-8"))
        return frames, stats


def _build_fixed_cn0_stream(
    seed: int,
    cn0_dbhz: float,
    n_frames: int,
    spacing_samples: int = 2_432,
) -> tuple[np.ndarray, list[BurstSpec]]:
    rng = np.random.default_rng(seed)
    lead = 2_048
    tail = 2_048
    n_samples = ((lead + n_frames * spacing_samples + tail) // 128 + 1) * 128
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)
    truth: list[BurstSpec] = []
    for i in range(n_frames):
        toa = float(lead + i * spacing_samples) + float(rng.uniform(-0.5, 0.5))
        freq_hz = float(rng.uniform(-1_000_000.0, 1_000_000.0))
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=toa,
            freq_hz=freq_hz,
            cn0_avg_dbhz=cn0_dbhz,
            phase_rad=float(rng.uniform(-np.pi, np.pi)),
        )
        truth.append(spec)
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)
    return iq, truth


def _eval_rtl_sensitivity_point(
    args: tuple[int, float, int],
) -> tuple[float, AccuracyMetrics, AccuracyMetrics, AccuracyMetrics, RefComparisonMetrics, dict[str, Any]]:
    idx, cn0, n_frames = args
    iq, truth = _build_fixed_cn0_stream(seed=5000 + idx, cn0_dbhz=cn0, n_frames=n_frames)
    q_i, q_q = quantize_adc(iq, adc_bits=12, align_msb=True)

    rtl_frames, stats = _run_harness_on_cs16(q_i, q_q, extra_args=["--disable-dc-notch"])
    m_rtl = evaluate_against_truth(rtl_frames, truth)

    gm_res = AdsbRxGoldenModel(ModelConfig(csr=RuntimeCsr(enable_dc_notch=False))).process_iq_q15(
        q_i, q_q
    )
    m_gm = evaluate_against_truth(gm_res.frames, truth)

    fl_frames = decode_float_reference(iq, enable_2bit=True, soft_gate_ratio=0.65)
    m_fl = evaluate_against_truth(fl_frames, truth)
    cmp_ref = compare_against_reference(rtl_frames, fl_frames)

    return cn0, m_rtl, m_gm, m_fl, cmp_ref, stats


def _eval_rtl_awgn_chunk(args: tuple[int, int]) -> tuple[int, int, int, int, dict[str, Any]]:
    seed, chunk_len = args
    rng = np.random.default_rng(seed)
    iq = generate_awgn(rng, chunk_len, noise_dbfs=-55.0)
    q_i, q_q = quantize_adc(iq, adc_bits=12, align_msb=True)

    f_2b, stats_2b = _run_harness_on_cs16(q_i, q_q)
    f_01, _ = _run_harness_on_cs16(q_i, q_q, extra_args=["--disable-2bit"])
    f_2i, _ = _run_harness_on_cs16(q_i, q_q, extra_args=["--require-icao-2bit"])
    return int(stats_2b["triggers_rx"]), len(f_01), len(f_2b), len(f_2i), stats_2b


def _eval_rtl_madrid_chunk(
    args: tuple[int, int, int, int],
) -> tuple[list[DecodedFrame], dict[str, Any]]:
    """Run RTL on a slice of Madrid ci16_le SigMF with leading overlap and trim to owned range."""
    chunk_start, chunk_end, overlap, total_samples = args
    read_start = max(0, chunk_start - overlap)
    # Align read_start to 128-sample hop boundary for deterministic warm-up
    read_start = (read_start // 128) * 128
    read_end = min(total_samples, chunk_end + 1024)
    read_len = ((read_end - read_start) // 128) * 128

    with tempfile.TemporaryDirectory(prefix="adsb_rtl_madrid_") as tmp:
        tmp_p = Path(tmp)
        out_jsonl = tmp_p / "frames.jsonl"
        out_stats = tmp_p / "stats.json"
        subprocess.run(
            [
                str(HARNESS_BIN),
                "--input",
                str(MADRID_DATA),
                "--format",
                "cs16",
                "--offset-samples",
                str(read_start),
                "--max-samples",
                str(read_len),
                "--disable-dc-notch",  # Madrid is clean 1090.0 MHz (~1 LSB DC); matches madrid_cuckoo_v1.jsonl
                "--rom-dir",
                str(RTL_GEN_DIR),
                "--out-jsonl",
                str(out_jsonl),
                "--out-stats",
                str(out_stats),
            ],
            check=True,
        )
        frames = _load_jsonl_frames(out_jsonl, toa_offset_samples=read_start)
        stats = json.loads(out_stats.read_text(encoding="utf-8"))

    owned = [f for f in frames if chunk_start <= f.toa_samples < chunk_end]
    return owned, stats


def test_rtl_montecarlo_sensitivity_curve_and_accuracy(rtl_generated_dir: Path) -> None:
    """Full RTL C_avg/N0 sweep (63..74 dB-Hz, 200 frames/pt) vs Float Ref & Python Golden Model."""
    _ensure_harness_built()
    cn0_grid = [63.0, 64.0, 65.0, 66.0, 67.0, 68.0, 69.0, 70.0, 72.0, 74.0]
    n_frames = 200
    tasks = [(idx, cn0, n_frames) for idx, cn0 in enumerate(cn0_grid)]

    with ProcessPoolExecutor(max_workers=min(_MAX_WORKERS, len(tasks))) as pool:
        results = list(pool.map(_eval_rtl_sensitivity_point, tasks))

    rtl_rates: list[float] = []
    gm_rates: list[float] = []
    fl_rates: list[float] = []

    print(f"\n--- Tier 3 RTL Sensitivity Curve (200 frames/pt, 12-bit ADC, {_MAX_WORKERS} cores) ---")
    print(
        f"{'C_avg/N0':>8} | {'Float%':>7} | {'PyGM%':>7} | {'RTL%':>7} | "
        f"{'TOA_rms':>7} | {'dTOA99':>7} | {'dFrq99':>7} | {'CN0_b':>7} | {'CN0_95':>6} | {'kSps':>6}"
    )

    for cn0, m_rtl, m_gm, m_fl, cmp_ref, st in results:
        rtl_rates.append(m_rtl.decode_rate)
        gm_rates.append(m_gm.decode_rate)
        fl_rates.append(m_fl.decode_rate)

        print(
            f"{cn0:8.1f} | {100*m_fl.decode_rate:6.1f}% | {100*m_gm.decode_rate:6.1f}% | "
            f"{100*m_rtl.decode_rate:6.1f}% | {m_rtl.toa_rmse_ns:5.1f}ns | "
            f"{cmp_ref.toa_diff_p99_ns:5.1f}ns | {cmp_ref.freq_diff_p99_hz:5.1f}Hz | "
            f"{m_rtl.cn0_bias_db:+6.2f}dB | {m_rtl.cn0_p95_abs_db:5.2f}dB | {st['throughput_ksps']:6.1f}"
        )

    rtl_50 = interpolate_cn0_at_rate(cn0_grid, rtl_rates, 0.50)
    gm_50 = interpolate_cn0_at_rate(cn0_grid, gm_rates, 0.50)
    fl_50 = interpolate_cn0_at_rate(cn0_grid, fl_rates, 0.50)
    rtl_90 = interpolate_cn0_at_rate(cn0_grid, rtl_rates, 0.90)
    gm_90 = interpolate_cn0_at_rate(cn0_grid, gm_rates, 0.90)
    fl_90 = interpolate_cn0_at_rate(cn0_grid, fl_rates, 0.90)

    print(
        f"50% knee: Float={fl_50:.2f}, PyGM={gm_50:.2f}, RTL={rtl_50:.2f} dB-Hz "
        f"(RTL-Float={rtl_50 - fl_50:+.3f} dB, RTL-GM={rtl_50 - gm_50:+.3f} dB)"
    )
    print(
        f"90% knee: Float={fl_90:.2f}, PyGM={gm_90:.2f}, RTL={rtl_90:.2f} dB-Hz "
        f"(RTL-Float={rtl_90 - fl_90:+.3f} dB, RTL-GM={rtl_90 - gm_90:+.3f} dB)"
    )

    for cn0, m_rtl, _m_gm, _m_fl, cmp_ref, st in results:
        assert m_rtl.shift_duplicates == 0
        assert st["ring_overrun"] == 0
        assert st["dropped_fifo_full"] == 0
        assert st["dropped_stale"] == 0
        assert st["frame_drop"] == 0
        if cn0 >= 72.0:
            assert m_rtl.decode_rate >= 0.998
            assert m_rtl.cn0_p95_abs_db <= 0.50
        if cn0 >= 70.0:
            assert m_rtl.toa_rmse_ns <= 15.0
            assert cmp_ref.toa_diff_p99_ns <= 25.0
            assert cmp_ref.freq_diff_p99_hz <= 250.0
            assert abs(m_rtl.cn0_bias_db) <= 0.20
        elif 66.0 <= cn0 < 70.0:
            assert m_rtl.toa_p95_ns <= 62.5
            assert cmp_ref.toa_diff_p95_ns <= 62.5
            assert cmp_ref.freq_diff_p95_hz <= 600.0
            assert abs(m_rtl.cn0_bias_db) <= 0.25

    assert abs(rtl_50 - fl_50) <= 0.25
    assert abs(rtl_90 - fl_90) <= 0.25
    assert abs(rtl_50 - gm_50) <= 0.10
    assert abs(rtl_90 - gm_90) <= 0.10


def test_rtl_1s_pure_awgn_false_positive_rate(rtl_generated_dir: Path) -> None:
    """1.0 s pure AWGN (8,000,000 samples) RTL false-positive rate audit."""
    _ensure_harness_built()
    n_chunks = 16
    chunk_len = 500_000  # 16 * 500k = 8,000,000 samples = 1.000 s
    tasks = [(8800 + i, chunk_len) for i in range(n_chunks)]

    with ProcessPoolExecutor(max_workers=min(_MAX_WORKERS, n_chunks)) as pool:
        res = list(pool.map(_eval_rtl_awgn_chunk, tasks))

    total_trigs = sum(r[0] for r in res)
    fp_01 = sum(r[1] for r in res)
    fp_2b = sum(r[2] for r in res)
    fp_2i = sum(r[3] for r in res)

    print(
        f"\nTier 3 RTL 1.0s AWGN (8M samples): triggers={total_trigs}, "
        f"FP(0/1-bit)={fp_01}, FP(2-bit soft-gated)={fp_2b}, FP(2-bit soft+ICAO)={fp_2i}"
    )
    assert fp_01 == 0
    assert fp_2i == 0
    assert fp_2b <= 1
    for r in res:
        st = r[4]
        assert st["ring_overrun"] == 0
        assert st["dropped_fifo_full"] == 0
        assert st["dropped_stale"] == 0


def test_rtl_madrid_1090_sigmf_capture(rtl_generated_dir: Path) -> None:
    """Full 20.0 s real-world Madrid 1090 MHz 8 Msps SigMF capture on AdsbRxCore RTL."""
    if not MADRID_DATA.exists() or not MADRID_GM_JSONL.exists():
        pytest.skip("Madrid 1090 SigMF dataset not present")
    _ensure_harness_built()

    total_samples = MADRID_DATA.stat().st_size // 4
    n_chunks = _MAX_WORKERS
    overlap = 32_768  # 4.1 ms warm-up (DC blocker + OS-CFAR + spur tracker + ICAO context)
    step = (total_samples + n_chunks - 1) // n_chunks
    tasks = [
        (i * step, min(total_samples, (i + 1) * step), overlap, total_samples)
        for i in range(n_chunks)
    ]

    with ProcessPoolExecutor(max_workers=n_chunks) as pool:
        chunk_results = list(pool.map(_eval_rtl_madrid_chunk, tasks))

    rtl_frames: list[DecodedFrame] = []
    tot_ovr = tot_drop_fifo = tot_drop_stale = tot_fdrop = 0
    for frs, st in chunk_results:
        rtl_frames.extend(frs)
        tot_ovr += int(st["ring_overrun"])
        tot_drop_fifo += int(st["dropped_fifo_full"])
        tot_drop_stale += int(st["dropped_stale"])
        tot_fdrop += int(st["frame_drop"])

    rtl_frames.sort(key=lambda f: f.toa_samples_uq48_16)
    gm_frames = _load_jsonl_frames(MADRID_GM_JSONL)
    fl_frames = _load_jsonl_frames(MADRID_FL_JSONL)

    rtl_pays = {f.payload_112 for f in rtl_frames}
    gm_pays = {f.payload_112 for f in gm_frames}
    fl_pays = {f.payload_112 for f in fl_frames}

    inter_gm = len(rtl_pays & gm_pays) / max(1, len(gm_pays))
    inter_fl = len(rtl_pays & fl_pays) / max(1, len(fl_pays))
    base_gm_fl = len(gm_pays & fl_pays) / max(1, len(fl_pays))
    rel_diff_gm = (len(rtl_frames) - len(gm_frames)) / max(1, len(gm_frames))
    rel_diff_fl = (len(rtl_frames) - len(fl_frames)) / max(1, len(fl_frames))

    print(
        f"\nTier 3 RTL 20s Madrid 1090 SigMF ({total_samples/1e6:.2f}M samples): "
        f"RTL={len(rtl_frames)} frames, PyGM={len(gm_frames)} ({rel_diff_gm*100:+.2f}%), "
        f"Float={len(fl_frames)} ({rel_diff_fl*100:+.2f}%), "
        f"unique_pay_match(vs GM)={inter_gm*100:.2f}%, (vs Float)={inter_fl*100:.2f}% "
        f"(PyGM vs Float baseline={base_gm_fl*100:.2f}%), "
        f"drops(fifo={tot_drop_fifo}, stale={tot_drop_stale}, ovr={tot_ovr}, frame={tot_fdrop})"
    )

    assert abs(rel_diff_gm) <= 0.015, f"RTL vs PyGM frame count delta {rel_diff_gm*100:+.2f}% > +-1.5%"
    assert abs(rel_diff_fl) <= 0.015, f"RTL vs Float frame count delta {rel_diff_fl*100:+.2f}% > +-1.5%"
    assert inter_gm >= 0.98, f"RTL vs PyGM payload intersection {inter_gm*100:.2f}% < 98%"
    assert inter_fl >= (base_gm_fl - 0.005), (
        f"RTL vs Float intersection {inter_fl*100:.2f}% below PyGM-Float baseline {base_gm_fl*100:.2f}%"
    )
    assert tot_ovr == 0
    assert tot_drop_fifo == 0
    assert tot_drop_stale == 0
    assert tot_fdrop == 0
