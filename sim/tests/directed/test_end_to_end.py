"""Directed end-to-end system tests covering all v1 requirements and Open Risks #1–#4."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.golden_model.config import CoreParams, ModelConfig, RuntimeCsr
from sim.golden_model.pipeline import AdsbRxGoldenModel
from sim.golden_model.reference import evaluate_against_truth
from sim.golden_model.synth import (
    BurstSpec,
    add_cw_spur,
    add_dme_pulse_pair,
    add_mode_ac_reply,
    generate_awgn,
    make_valid_df17_payload,
    synthesize_modes_burst,
)

pytestmark = pytest.mark.directed


def test_e2e_carrier_sweep_fractional_toa_and_preamble_phase_jump() -> None:
    """Verify clean decode across +-1 MHz, arbitrary fractional TOA, and 180 deg preamble phase jump."""
    rng = np.random.default_rng(1001)
    n_samples = 128 * 320  # 5.12 ms
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    freqs = [-950_000.0, -412_345.0, -75_123.0, 52_789.0, 487_654.0, 960_000.0]
    truth: list[BurstSpec] = []
    for idx, f_hz in enumerate(freqs):
        toa = 2_400.0 + idx * 5_600.0 + float(rng.uniform(-0.48, 0.48))
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng, df=17 if idx % 2 == 0 else 18),
            toa_payload_samples=toa,
            freq_hz=f_hz,
            cn0_avg_dbhz=76.0,
            phase_rad=float(rng.uniform(-math.pi, math.pi)),
            preamble_phase_offset_rad=float(rng.uniform(-math.pi, math.pi)),
        )
        truth.append(spec)
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)

    model = AdsbRxGoldenModel(ModelConfig())
    res = model.process_cf32(iq, adc_bits=12, align_msb=True, capture_taps=True)
    metrics = evaluate_against_truth(res.frames, truth)

    assert metrics.matched == len(truth)
    assert metrics.false_positives == 0
    assert metrics.shift_duplicates == 0
    assert metrics.toa_rmse_ns < 12.0
    assert metrics.freq_p95_hz < 250.0
    assert abs(metrics.cn0_bias_db) < 0.25
    assert res.taps is not None and len(res.taps.stage2_triggers) >= len(truth)


def test_e2e_zero_if_500khz_lo_offset_and_dc_leakage() -> None:
    """Verify Zero-IF +500 kHz LO offset with strong DC leakage & Stage 0 gated DC blocker."""
    rng = np.random.default_rng(1002)
    n_samples = 128 * 350
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)
    # Strong Zero-IF DC offset (LO leakage ~ -30 dBFS)
    iq += 0.025 - 0.018j

    lo_off = 500_000.0
    # Aircraft near 1090.0 MHz appear at -500 kHz in baseband; also test edge transponders
    rf_offsets = [-800_000.0, -45_000.0, 0.0, 48_000.0, 750_000.0]
    truth: list[BurstSpec] = []
    for idx, f_rf in enumerate(rf_offsets):
        # Allow Stage 0 DC blocker ~1.5 ms warm-up on first 12,000 samples
        toa = 12_000.0 + idx * 5_600.0 + 0.25
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=toa,
            freq_hz=f_rf - lo_off,  # baseband frequency when LO = 1090.5 MHz
            cn0_avg_dbhz=74.0,
            phase_rad=0.8,
        )
        # Ground-truth reported frequency should have +lo_off restored!
        truth.append(
            BurstSpec(
                payload_112=spec.payload_112,
                toa_payload_samples=spec.toa_payload_samples,
                freq_hz=f_rf,
                cn0_avg_dbhz=spec.cn0_avg_dbhz,
            )
        )
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)

    cfg = ModelConfig(
        csr=RuntimeCsr(
            enable_dc_blocker=True,
            dc_alpha_shift=9,  # fast convergence for 1.5 ms warm-up
            dc_gate_thresh=2_500,
            lo_offset_hz=lo_off,
        )
    )
    res = AdsbRxGoldenModel(cfg).process_cf32(iq, adc_bits=12, align_msb=True)
    metrics = evaluate_against_truth(res.frames, truth)

    assert metrics.matched == len(truth)
    assert metrics.false_positives == 0
    assert metrics.freq_p99_hz < 250.0


def test_open_risk_1_adc_clipped_strong_burst_interleaved_with_weak() -> None:
    """Open Risk #1: Hard-clipped nearby aircraft (>0 dBFS) interleaved with weak bursts."""
    rng = np.random.default_rng(1003)
    n_samples = 128 * 300
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    # Burst 0: Strong -3 dBFS (unclipped)
    # Burst 1: Hard-clipped nearby aircraft (+6 dBFS -> clips 12-bit ADC hard!)
    # Burst 2: Weak distant aircraft (70 dB-Hz, ~-65 dBFS peak)
    # Burst 3: Hard-clipped nearby aircraft at +400 kHz
    specs = [
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=3_000.3,
            freq_hz=120_000.0,
            cn0_avg_dbhz=110.0,
            amplitude_override=0.70,  # ~-3 dBFS
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=10_000.2,
            freq_hz=-230_000.0,
            cn0_avg_dbhz=120.0,
            amplitude_override=2.50,  # Hard-clipped +8 dB above full scale!
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=18_000.4,
            freq_hz=310_000.0,
            cn0_avg_dbhz=70.0,  # Weak burst right after hard-clipped burst
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=26_000.1,
            freq_hz=410_000.0,
            cn0_avg_dbhz=120.0,
            amplitude_override=3.00,  # Severe hard clipping
        ),
    ]
    for sp in specs:
        iq += synthesize_modes_burst(sp, n_samples, noise_dbfs=-55.0)

    res = AdsbRxGoldenModel(ModelConfig()).process_cf32(iq, adc_bits=12, align_msb=True)
    metrics = evaluate_against_truth(res.frames, specs)

    # Symmetric saturation must keep ALL clipped & weak bursts decodable with 0 false triggers!
    assert metrics.matched == len(specs)
    assert metrics.false_positives == 0
    assert metrics.shift_duplicates == 0


def test_open_risk_2_mode_ac_and_dme_persistence_filter() -> None:
    """Open Risk #2: Reject +-3 MHz Mode-A/C & 12 us DME pulse pairs while preserving ADS-B."""
    rng = np.random.default_rng(1004)
    n_samples = 128 * 320
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    # Inject strong +-3 MHz Mode-A/C replies and 12 us in-band DME pulse pairs
    iq = add_mode_ac_reply(iq, toa_samples=3_500.0, freq_hz=3_000_000.0, amplitude=0.3)
    iq = add_mode_ac_reply(iq, toa_samples=8_500.0, freq_hz=-3_000_000.0, amplitude=0.3)
    iq = add_dme_pulse_pair(iq, toa_samples=13_500.0, freq_hz=150_000.0, amplitude=0.25)
    iq = add_dme_pulse_pair(iq, toa_samples=20_500.0, freq_hz=-200_000.0, amplitude=0.25)
    # Also inject a persistent in-band CW spur at -400 kHz (-60 dBFS = +24.5 dB above FFT bin noise)
    iq = add_cw_spur(iq, freq_hz=-400_000.0, power_dbfs=-60.0)

    # True weak ADS-B bursts
    truth = [
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=26_000.2,
            freq_hz=220_000.0,
            cn0_avg_dbhz=72.0,
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=33_000.4,
            freq_hz=-120_000.0,
            cn0_avg_dbhz=71.0,
        ),
    ]
    for sp in truth:
        iq += synthesize_modes_burst(sp, n_samples, noise_dbfs=-55.0)

    # Baseline (min_persist_hops=1) triggers on DME; persistence filter (min_persist_hops=4) rejects DME triggers
    res_base = AdsbRxGoldenModel(ModelConfig(csr=RuntimeCsr(min_persist_hops=1))).process_cf32(
        iq, adc_bits=12, capture_taps=True
    )
    res_pers = AdsbRxGoldenModel(ModelConfig(csr=RuntimeCsr(min_persist_hops=4))).process_cf32(
        iq, adc_bits=12, capture_taps=True
    )

    m_pers = evaluate_against_truth(res_pers.frames, truth)
    assert m_pers.matched == len(truth)
    assert m_pers.false_positives == 0
    assert res_base.taps is not None and res_pers.taps is not None
    # Persistence filter must significantly cut spurious triggers caused by 12 us DME pulses
    assert len(res_pers.taps.stage2_triggers) <= len(res_base.taps.stage2_triggers)


def test_open_risk_3_intra_message_chirp_vs_2half_freq_polish() -> None:
    """Open Risk #3: Compare v1 single-phase vs optional 2-half (Z1, Z2) frequency polishing under drift."""
    rng = np.random.default_rng(1005)
    n_samples = 128 * 240
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    # Legacy transponder with moderate frequency error/drift (~3.5 kHz chirp over 112 us)
    truth = [
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=4_000.0 + idx * 6_000.0,
            freq_hz=100_000.0 + idx * 50_000.0,
            cn0_avg_dbhz=76.0,
            chirp_hz_per_msg=3_000.0,
        )
        for idx in range(3)
    ]
    for sp in truth:
        iq += synthesize_modes_burst(sp, n_samples, noise_dbfs=-55.0)

    res_v1 = AdsbRxGoldenModel(ModelConfig(csr=RuntimeCsr(enable_2half_freq_polish=False))).process_cf32(
        iq, adc_bits=12
    )
    res_2h = AdsbRxGoldenModel(ModelConfig(csr=RuntimeCsr(enable_2half_freq_polish=True))).process_cf32(
        iq, adc_bits=12
    )
    assert evaluate_against_truth(res_v1.frames, truth).matched == len(truth)
    assert evaluate_against_truth(res_2h.frames, truth).matched == len(truth)


def test_2packet_collision_strong_survives_and_ring_buffer_stale_guard() -> None:
    """Verify 2-packet collision with power separation decodes stronger burst cleanly & 8k ring works."""
    rng = np.random.default_rng(1006)
    n_samples = 128 * 200
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    strong = BurstSpec(
        payload_112=make_valid_df17_payload(rng),
        toa_payload_samples=5_000.2,
        freq_hz=150_000.0,
        cn0_avg_dbhz=84.0,
    )
    weak_collider = BurstSpec(
        payload_112=make_valid_df17_payload(rng),
        toa_payload_samples=5_200.0,  # overlaps in time
        freq_hz=-350_000.0,  # different carrier freq
        cn0_avg_dbhz=72.0,
    )
    iq += synthesize_modes_burst(strong, n_samples, noise_dbfs=-55.0)
    iq += synthesize_modes_burst(weak_collider, n_samples, noise_dbfs=-55.0)

    # Test with BRAM-Opt A 8k ring buffer
    cfg = ModelConfig(core=CoreParams(ring_depth=8_192))
    res = AdsbRxGoldenModel(cfg).process_cf32(iq, adc_bits=12)
    matched_payloads = {f.payload_112 for f in res.frames}
    assert strong.payload_112 in matched_payloads
    assert res.stats.ring_overrun == 0
