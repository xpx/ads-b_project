"""Unit tests for Stage 2: bias-corrected parabolic freq, OS-CFAR, band mask & CW spur blanker."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.golden_model.config import CoreParams, RuntimeCsr
from sim.golden_model.fixed_point import quantize_adc
from sim.golden_model.stage1_fft import Stage1OverlappedFft
from sim.golden_model.stage2_detector import (
    Stage2PeakDetector,
    bin_delta_to_freq_codes,
    parabolic_freq_offset_q15,
)
from sim.golden_model.synth import add_cw_spur, generate_awgn

pytestmark = pytest.mark.unit


def test_parabolic_bias_correction_under_45hz() -> None:
    """Sweep true sub-bin offsets across [-0.5, +0.5] and verify LUT residual bias < 45 Hz."""
    core = CoreParams()
    max_err_hz = 0.0
    for d_true in np.linspace(-0.49, 0.49, 99):
        p_m = int(round((np.sinc((d_true + 1.0) * 0.5) ** 2) * 1e10))
        p_0 = int(round((np.sinc(d_true * 0.5) ** 2) * 1e10))
        p_p = int(round((np.sinc((d_true - 1.0) * 0.5) ** 2) * 1e10))
        d_q15 = parabolic_freq_offset_q15(p_m, p_0, p_p, use_sqrt=False)
        d_est = d_q15 / float(1 << 15)
        err_hz = abs(d_est - d_true) * core.bin_spacing_hz
        max_err_hz = max(max_err_hz, err_hz)
    assert max_err_hz < 45.0


def test_bin_delta_to_freq_codes_signed_wrap() -> None:
    core = CoreParams()
    # Positive bin +100, delta = +0.25
    fq, step = bin_delta_to_freq_codes(100, 8192, 1792)
    f_hz = (fq / float(1 << 31)) * core.fs_hz
    assert abs(f_hz - 100.25 * core.bin_spacing_hz) < 1.0

    # Negative bin -100 (1692), delta = -0.25
    fq_neg, step_neg = bin_delta_to_freq_codes(1792 - 100, -8192, 1792)
    f_hz_neg = (fq_neg / float(1 << 31)) * core.fs_hz
    assert abs(f_hz_neg - (-100.25 * core.bin_spacing_hz)) < 1.0
    assert (step + step_neg) & ((1 << 28) - 1) in (0, 1, (1 << 28) - 1)


def test_stage2_rejects_out_of_band_mode_ac_and_masks_cw_spur() -> None:
    """Verify +-3 MHz tone is ignored by Mode-S mask and persistent in-band CW spur is blanked."""
    core = CoreParams()
    csr = RuntimeCsr(
        lo_offset_hz=0.0,
        enable_spur_blanker=True,
        spur_alpha_shift=4,  # fast convergence for unit test
        spur_thresh_db=4.5,
    )
    fft = Stage1OverlappedFft(core)
    det = Stage2PeakDetector(core, csr)

    rng = np.random.default_rng(55)
    n_samples = 128 * 90  # ~1.4 ms
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)
    # Out-of-band CW tone at +3.0 MHz (-45 dBFS = +39.5 dB above bin noise, outside Mode-S mask)
    iq = add_cw_spur(iq, freq_hz=672 * core.bin_spacing_hz, power_dbfs=-45.0)
    # Persistent in-band CW spur at +250 kHz (-60 dBFS = +24.5 dB above bin noise -> blinds without blanker!)
    iq = add_cw_spur(iq, freq_hz=56 * core.bin_spacing_hz, power_dbfs=-60.0)

    qi, qq = quantize_adc(iq, adc_bits=12, align_msb=True)
    ws, mr, mi = fft.process_stream_batch(qi, qq)

    late_triggers = []
    for idx in range(len(ws)):
        trig = det.process_hop(int(ws[idx]), mr[idx], mi[idx])
        # After spur tracker converges (~45 hops), the persistent CW spur must be blanked
        if idx >= 45 and trig is not None:
            late_triggers.append(trig)

    assert len(late_triggers) == 0
    # Verify noise floor estimate sits close to theoretical mean bin power for -55 dBFS
    sigma2_q15 = (10.0 ** (-55.0 / 10.0)) * (32767.0**2)
    expected_nf = sigma2_q15 * (7.0 / (8.0 * (1 << (2 * core.combine_mag_shift))))
    ratio_db = abs(10.0 * math.log10(det.noise_floor_u36 / expected_nf))
    assert ratio_db < 1.0
