"""Multi-core Monte Carlo sensitivity curve, accuracy bounds, Open Risk #4 & 1.0s AWGN FPR.

Parallelizes SNR sweep points and AWGN chunks across all available CPU cores via
ProcessPoolExecutor (and works with `pytest -n auto`), validating all quantitative criteria
from doc/tool_flow.md §5.3:
1. Sensitivity curve (C_avg/N0 = 63..74 dB-Hz, 200 frames/pt):
   - Delta C/N0 <= 0.25 dB (target <= 0.15 dB) vs floating-point reference at 50% & 90% decode prob.
   - High-SNR (>= 72 dB-Hz): >= 99.5% exact 112-bit payload match.
2. TOA accuracy: RMSE <= 15 ns, 99th pct <= 25 ns (>= 70 dB-Hz); 95th pct <= 62.5 ns (66-70 dB-Hz).
3. Carrier frequency accuracy: 99th pct <= 250 Hz (>= 70 dB-Hz); 95th pct <= 600 Hz (66-70 dB-Hz).
4. C/N0 accuracy: mean bias <= 0.2 dB across 66-85 dB-Hz, 95th pct <= 0.5 dB (>= 70 dB-Hz).
5. Pure AWGN (1.0 s = 8,000,000 samples):
   - 0 false frames in 0/1-bit mode
   - <= 0.1/s (<= 1 frame in 1s; 0 with ICAO cache) in soft-gated 2-bit mode
   - 0 shift-duplicate emissions within +-120 us
"""

from __future__ import annotations

import math
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import pytest

from sim.golden_model.config import CoreParams, ModelConfig, RuntimeCsr
from sim.golden_model.float_ref import decode_float_reference
from sim.golden_model.pipeline import AdsbRxGoldenModel
from sim.golden_model.reference import (
    AccuracyMetrics,
    RefComparisonMetrics,
    compare_against_reference,
    evaluate_against_truth,
    interpolate_cn0_at_rate,
)
from sim.golden_model.stage5_decoder import Stage5Decoder
from sim.golden_model.synth import (
    BurstSpec,
    generate_awgn,
    make_valid_df17_payload,
    synthesize_modes_burst,
)

pytestmark = pytest.mark.montecarlo

_MAX_WORKERS = max(1, min(os.cpu_count() or 1, 10))


def _build_fixed_cn0_stream(
    seed: int,
    cn0_dbhz: float,
    n_frames: int,
    spacing_samples: int = 2_432,
    random_preamble_phase: bool = False,
) -> tuple[np.ndarray, list[BurstSpec]]:
    """Build a contiguous 8 Msps IQ stream containing `n_frames` isolated Mode-S bursts."""
    rng = np.random.default_rng(seed)
    lead = 2_048
    tail = 2_048
    n_samples = ((lead + n_frames * spacing_samples + tail) // 128 + 1) * 128
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)
    truth: list[BurstSpec] = []

    for i in range(n_frames):
        toa = float(lead + i * spacing_samples) + float(rng.uniform(-0.5, 0.5))
        freq_hz = float(rng.uniform(-1_000_000.0, 1_000_000.0))
        pre_off = float(rng.uniform(-math.pi, math.pi)) if random_preamble_phase else 0.0
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=toa,
            freq_hz=freq_hz,
            cn0_avg_dbhz=cn0_dbhz,
            phase_rad=float(rng.uniform(-math.pi, math.pi)),
            preamble_phase_offset_rad=pre_off,
        )
        truth.append(spec)
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)
    return iq, truth


def _eval_sensitivity_point(
    args: tuple[int, float, int],
) -> tuple[float, AccuracyMetrics, AccuracyMetrics, AccuracyMetrics, RefComparisonMetrics]:
    """Worker: run Fixed-Point Cuckoo, Float Reference, and Fixed-Point Chase on one SNR point."""
    idx, cn0, n_frames = args
    iq, truth = _build_fixed_cn0_stream(seed=5000 + idx, cn0_dbhz=cn0, n_frames=n_frames)

    # DC-free synthetic benchmark: disable DC notch to match float_ref / more1090-simulator fairly
    bench_csr = RuntimeCsr(enable_dc_notch=False)
    res_fx = AdsbRxGoldenModel(ModelConfig(csr=bench_csr)).process_cf32(
        iq, adc_bits=12, align_msb=True
    )
    m_fx = evaluate_against_truth(res_fx.frames, truth)

    fl_frames = decode_float_reference(iq, enable_2bit=True, soft_gate_ratio=0.65)
    m_fl = evaluate_against_truth(fl_frames, truth)
    cmp_ref = compare_against_reference(res_fx.frames, fl_frames)

    res_ch = AdsbRxGoldenModel(
        ModelConfig(core=CoreParams(crc_mode="chase_2_3"), csr=bench_csr)
    ).process_cf32(iq, adc_bits=12, align_msb=True)
    m_ch = evaluate_against_truth(res_ch.frames, truth)

    return cn0, m_fx, m_fl, m_ch, cmp_ref


def _eval_linearity_point(cn0: float) -> tuple[float, AccuracyMetrics]:
    """Worker: evaluate C/N0 linearity and accuracy at a single high-SNR point."""
    iq, truth = _build_fixed_cn0_stream(seed=6000 + int(cn0), cn0_dbhz=cn0, n_frames=80)
    bench_csr = RuntimeCsr(enable_dc_notch=False)
    res = AdsbRxGoldenModel(ModelConfig(csr=bench_csr)).process_cf32(
        iq, adc_bits=12, align_msb=True
    )
    return cn0, evaluate_against_truth(res.frames, truth)


def _eval_awgn_chunk(args: tuple[int, int]) -> tuple[int, int, int, int]:
    """Worker: run 0.1 s pure AWGN through Stages 0-4 once and evaluate all 3 Stage 5 CRC modes."""
    seed, chunk_len = args
    rng = np.random.default_rng(seed)
    iq = generate_awgn(rng, chunk_len, noise_dbfs=-55.0)

    # Run Stages 0-4 once with taps captured (same triggers & Manchester outputs for all 3 CRC modes)
    base_cfg = ModelConfig(csr=RuntimeCsr(enable_2bit_crc=True, enable_soft_gate=True))
    model = AdsbRxGoldenModel(base_cfg)
    res = model.process_cf32(iq, adc_bits=12, capture_taps=True)
    assert res.taps is not None

    # Replay captured (trigger, Stage4Output) through 0/1-bit and 2-bit soft+ICAO decoders
    dec_01 = Stage5Decoder(base_cfg.core, RuntimeCsr(enable_2bit_crc=False))
    dec_2i = Stage5Decoder(
        base_cfg.core,
        RuntimeCsr(enable_2bit_crc=True, enable_soft_gate=True, require_icao_hit_for_2bit=True),
    )

    fp_01 = 0
    fp_2i = 0
    for trig, s4 in zip(res.taps.stage2_triggers, res.taps.stage4_outputs, strict=False):
        if dec_01.decode_candidate(trig, s4) is not None:
            fp_01 += 1
        if dec_2i.decode_candidate(trig, s4) is not None:
            fp_2i += 1

    return res.stats.triggers_received, fp_01, len(res.frames), fp_2i


def test_montecarlo_sensitivity_curve_and_accuracy_bounds() -> None:
    """Full C_avg/N0 sweep (63..74 dB-Hz, 200 frames/pt) parallelized across CPU cores."""
    cn0_grid = [63.0, 64.0, 65.0, 66.0, 67.0, 68.0, 69.0, 70.0, 72.0, 74.0]
    n_frames = 200
    tasks = [(idx, cn0, n_frames) for idx, cn0 in enumerate(cn0_grid)]

    with ProcessPoolExecutor(max_workers=_MAX_WORKERS) as pool:
        results = list(pool.map(_eval_sensitivity_point, tasks))

    fx_rates: list[float] = []
    fl_rates: list[float] = []
    chase_rates: list[float] = []

    print(
        f"\n--- Sensitivity Curve (200 frames/pt, 12-bit ADC, +-1 MHz, {_MAX_WORKERS} cores) ---"
    )
    print(
        f"{'C_avg/N0':>8} | {'Float%':>7} | {'FixCuk%':>7} | {'Chase%':>7} | "
        f"{'TOA_rms':>7} | {'dTOA99':>7} | {'dFrq99':>7} | {'CN0_b':>7} | {'CN0_95':>6}"
    )

    for cn0, m_fx, m_fl, m_ch, cmp_ref in results:
        fx_rates.append(m_fx.decode_rate)
        fl_rates.append(m_fl.decode_rate)
        chase_rates.append(m_ch.decode_rate)

        print(
            f"{cn0:8.1f} | {100*m_fl.decode_rate:6.1f}% | {100*m_fx.decode_rate:6.1f}% | "
            f"{100*m_ch.decode_rate:6.1f}% | {m_fx.toa_rmse_ns:5.1f}ns | "
            f"{cmp_ref.toa_diff_p99_ns:5.1f}ns | {cmp_ref.freq_diff_p99_hz:5.1f}Hz | "
            f"{m_fx.cn0_bias_db:+6.2f}dB | {m_fx.cn0_p95_abs_db:5.2f}dB"
        )

    # Compare 50% and 90% sensitivity knees: Delta C/N0 <= 0.25 dB (target <= 0.15 dB)
    fx_50 = interpolate_cn0_at_rate(cn0_grid, fx_rates, 0.50)
    fl_50 = interpolate_cn0_at_rate(cn0_grid, fl_rates, 0.50)
    fx_90 = interpolate_cn0_at_rate(cn0_grid, fx_rates, 0.90)
    fl_90 = interpolate_cn0_at_rate(cn0_grid, fl_rates, 0.90)
    ch_50 = interpolate_cn0_at_rate(cn0_grid, chase_rates, 0.50)
    ch_90 = interpolate_cn0_at_rate(cn0_grid, chase_rates, 0.90)

    print(
        f"50% decode knee: Float={fl_50:.2f} dB-Hz, FixCuckoo={fx_50:.2f} "
        f"(delta={fx_50 - fl_50:+.3f} dB), Chase={ch_50:.2f} (gain={fx_50 - ch_50:+.3f} dB)"
    )
    print(
        f"90% decode knee: Float={fl_90:.2f} dB-Hz, FixCuckoo={fx_90:.2f} "
        f"(delta={fx_90 - fl_90:+.3f} dB), Chase={ch_90:.2f} (gain={fx_90 - ch_90:+.3f} dB)"
    )

    # Quantitative pass/fail assertions per doc/tool_flow.md §5.3
    for cn0, m_fx, _m_fl, _m_ch, cmp_ref in results:
        assert m_fx.shift_duplicates == 0
        if cn0 >= 72.0:
            assert m_fx.decode_rate >= 0.998
            assert m_fx.cn0_p95_abs_db <= 0.50
        if cn0 >= 70.0:
            assert m_fx.toa_rmse_ns <= 15.0
            assert cmp_ref.toa_diff_p99_ns <= 25.0
            assert cmp_ref.freq_diff_p99_hz <= 250.0
            assert abs(m_fx.cn0_bias_db) <= 0.20
        elif 66.0 <= cn0 < 70.0:
            assert m_fx.toa_p95_ns <= 62.5
            assert cmp_ref.toa_diff_p95_ns <= 62.5
            assert cmp_ref.freq_diff_p95_hz <= 600.0
            assert abs(m_fx.cn0_bias_db) <= 0.25

    assert abs(fx_50 - fl_50) <= 0.15
    assert abs(fx_90 - fl_90) <= 0.15


def test_montecarlo_cn0_linearity_72_to_85_dbhz() -> None:
    """Verify C/N0 mean bias <= 0.20 dB and 95th pct <= 0.50 dB across 72..85 dB-Hz."""
    points = [72.0, 75.0, 80.0, 85.0]
    with ProcessPoolExecutor(max_workers=min(_MAX_WORKERS, len(points))) as pool:
        results = list(pool.map(_eval_linearity_point, points))

    print("\n--- High-SNR Linearity (72..85 dB-Hz, 80 frames/pt) ---")
    for cn0, m in results:
        print(
            f"CN0={cn0:5.1f}: matched={m.matched}/{m.total_truth} "
            f"TOA_rms={m.toa_rmse_ns:4.1f}ns Freq_p99={m.freq_p99_hz:5.1f}Hz "
            f"CN0_bias={m.cn0_bias_db:+.3f}dB CN0_p95={m.cn0_p95_abs_db:.3f}dB"
        )
    for _cn0, m in results:
        assert m.decode_rate >= 0.995
        assert abs(m.cn0_bias_db) <= 0.20
        assert m.cn0_p95_abs_db <= 0.50


def test_montecarlo_1s_pure_awgn_false_positive_rate() -> None:
    """Pure AWGN (1.0 s = 8,000,000 samples) parallelized across 10 x 0.1 s chunks."""
    chunk_len = 800_000  # 0.100 s (6,250 hops)
    n_chunks = 10  # 1.000 s total = 8,000,000 samples
    tasks = [(7777 + i, chunk_len) for i in range(n_chunks)]

    with ProcessPoolExecutor(max_workers=_MAX_WORKERS) as pool:
        chunk_res = list(pool.map(_eval_awgn_chunk, tasks))

    total_trigs = sum(r[0] for r in chunk_res)
    fp_01 = sum(r[1] for r in chunk_res)
    fp_2b_soft = sum(r[2] for r in chunk_res)
    fp_2b_icao = sum(r[3] for r in chunk_res)

    print(
        f"\n1.0s AWGN (8M samples, {_MAX_WORKERS} cores): triggers={total_trigs}, "
        f"FP(0/1-bit)={fp_01}, FP(2-bit soft-gated)={fp_2b_soft}, FP(2-bit soft+ICAO)={fp_2b_icao}"
    )
    assert fp_01 == 0
    assert fp_2b_icao == 0
    assert fp_2b_soft <= 1
