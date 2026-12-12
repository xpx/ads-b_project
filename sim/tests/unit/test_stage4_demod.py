"""Unit tests for Stage 4: CORDIC atan2, 2-pass NCO phase sync & Manchester matched filter."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.golden_model.config import CoreParams, RuntimeCsr
from sim.golden_model.fixed_point import quantize_adc
from sim.golden_model.stage4_demod import Stage4CoherentDemod, cordic_atan2_u28
from sim.golden_model.synth import BurstSpec, make_valid_df17_payload, synthesize_modes_burst

pytestmark = pytest.mark.unit


def test_cordic_atan2_all_quadrants() -> None:
    max_err_rad = 0.0
    for angle in np.linspace(-math.pi + 0.01, math.pi - 0.01, 73):
        mag = 2_000_000.0
        z_re = int(round(mag * math.cos(angle)))
        z_im = int(round(mag * math.sin(angle)))
        got_u28 = cordic_atan2_u28(z_re, z_im)
        got_rad = (got_u28 / float(1 << 28)) * 2.0 * math.pi
        # Wrap phase difference to (-pi, pi]
        diff = math.atan2(math.sin(got_rad - angle), math.cos(got_rad - angle))
        max_err_rad = max(max_err_rad, abs(diff))
    assert max_err_rad < 5e-4  # < 0.03 deg


@pytest.mark.parametrize("phase_rad", [0.0, 0.7, math.pi / 2, 2.4, math.pi, -2.1, -math.pi / 2, -0.3])
def test_stage4_2pass_cancels_arbitrary_carrier_phase(phase_rad: float) -> None:
    """Verify Pass 1 + Pass 2 align arbitrary carrier phase onto +I so all 112 bits decode cleanly."""
    core = CoreParams()
    csr = RuntimeCsr()
    s4 = Stage4CoherentDemod(core, csr)

    rng = np.random.default_rng(11)
    payload = make_valid_df17_payload(rng)
    freq_hz = 137_500.0
    spec = BurstSpec(
        payload_112=payload,
        toa_payload_samples=128.0,  # centered inside 1,160-sample window
        freq_hz=freq_hz,
        cn0_avg_dbhz=90.0,
        phase_rad=phase_rad,
        preamble_phase_offset_rad=math.pi,  # 180 deg inverted preamble must NOT corrupt phase sync!
        amplitude_override=0.35,
    )
    iq = synthesize_modes_burst(spec, n_samples=1160, fs_hz=core.fs_hz)
    qi, qq = quantize_adc(iq, adc_bits=12, align_msb=True)

    freq_q1_31 = int(round((freq_hz / core.fs_hz) * (1 << 31)))
    nco_step = ((freq_q1_31 + 4) >> 3) & ((1 << 28) - 1)
    out = s4.process_window(qi, qq, nco_step, freq_q1_31)

    # Read 112 bits at exact tau = 128
    m_bits = out.manchester_m[128 : 128 + 112 * 8 : 8]
    got_payload = 0
    for val in m_bits:
        got_payload = (got_payload << 1) | (1 if val >= 0 else 0)
    assert got_payload == payload
