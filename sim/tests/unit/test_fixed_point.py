"""Unit tests for fixed-point arithmetic primitives."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.golden_model.fixed_point import (
    clz_u,
    complex_mul18,
    dsp_mul18,
    log2_q8_8_to_db_q8_8,
    pack_e6m12,
    pwl_log2_q8_8,
    quantize_adc,
    round_convergent_shift,
    sat_signed,
    unpack_e6m12,
)

pytestmark = pytest.mark.unit


def test_symmetric_saturation_scalar_and_vector() -> None:
    assert sat_signed(32768, 16) == 32767
    assert sat_signed(-32768, 16) == -32767
    assert sat_signed(-131072, 18) == -131071
    assert sat_signed(131072, 18) == 131071

    arr = np.array([-40000, -32768, -32767, 0, 32767, 32768, 40000], dtype=np.int64)
    got = sat_signed(arr, 16)
    expected = np.array([-32767, -32767, -32767, 0, 32767, 32767, 32767], dtype=np.int64)
    assert np.array_equal(got, expected)


def test_convergent_round_half_to_even() -> None:
    # Exact ties at shift=1: 0.5->0, 1.5->2, 2.5->2, -0.5->0, -1.5->-2, -2.5->-2
    cases = [
        (1, 0),
        (3, 2),
        (5, 2),
        (7, 4),
        (-1, 0),
        (-3, -2),
        (-5, -2),
        (-7, -4),
    ]
    for x, exp in cases:
        assert round_convergent_shift(x, 1) == exp

    arr = np.array([c[0] for c in cases], dtype=np.int64)
    exp_arr = np.array([c[1] for c in cases], dtype=np.int64)
    assert np.array_equal(round_convergent_shift(arr, 1), exp_arr)

    # Shift=3 ties (half=4): 4->0, 12->2, -4->0, -12->-2, 5->1, -5->-1
    assert round_convergent_shift(4, 3) == 0
    assert round_convergent_shift(12, 3) == 2
    assert round_convergent_shift(-4, 3) == 0
    assert round_convergent_shift(-12, 3) == -2
    assert round_convergent_shift(5, 3) == 1
    assert round_convergent_shift(-5, 3) == -1


def test_dsp_mul18_enforces_signed_18bit_operands() -> None:
    assert dsp_mul18(131071, -131072) == 131071 * (-131072)
    with pytest.raises(ValueError, match="signed 18-bit"):
        dsp_mul18(131072, 1)
    with pytest.raises(ValueError, match="signed 18-bit"):
        dsp_mul18(1, -131073)
    with pytest.raises(ValueError, match="signed 18-bit"):
        dsp_mul18(np.array([0, 200000], dtype=np.int64), np.array([1, 1], dtype=np.int64))


def test_complex_mul18_unity_rotation() -> None:
    # Multiply (10000 + j*5000) by -j (0 - j*2^17 -> saturated to -131071)
    re, im = complex_mul18(10000, 5000, 0, -131071, shift=17, out_bits=18)
    assert abs(int(re) - 5000) <= 1
    assert abs(int(im) - (-10000)) <= 1


def test_clz_and_e6m12_roundtrip() -> None:
    assert clz_u(0, 36) == 36
    assert clz_u(1, 36) == 35
    assert clz_u(1 << 35, 36) == 0

    rng = np.random.default_rng(42)
    for exp in range(0, 35):
        vals = rng.integers(1 << exp, min((1 << (exp + 1)), (1 << 36) - 1), size=20)
        for v in vals:
            code = pack_e6m12(int(v))
            assert 0 <= code < (1 << 18)
            rec = unpack_e6m12(code)
            rel_err = abs(rec - int(v)) / max(1, int(v))
            assert rel_err < 1.0 / 2048.0 + 1e-9


def test_pwl_log2_accuracy_under_0_05_db() -> None:
    # Verify pwl_log2_q8_8 accuracy in bits up to 52-bit values (R^2 range)
    max_bits_err = 0.0
    for val in [1, 2, 3, 7, 15, 16, 31, 100, 1023, 65535, 12345678, (1 << 35) + 987654321, (1 << 52) + 77]:
        got_bits = pwl_log2_q8_8(val) / 256.0
        true_bits = math.log2(val)
        max_bits_err = max(max_bits_err, abs(got_bits - true_bits))
    assert max_bits_err < 0.01  # < 0.03 dB equivalent

    # Verify Q8.8 dB conversion across the full signed Q8.8 representable range (<= 127 dB)
    max_db_err = 0.0
    for val in [1, 2, 3, 7, 15, 16, 31, 100, 1023, 65535, 12345678, (1 << 35) + 987654321, 10**12]:
        got_log2 = pwl_log2_q8_8(val)
        got_db = log2_q8_8_to_db_q8_8(got_log2) / 256.0
        true_db = 10.0 * math.log10(val)
        max_db_err = max(max_db_err, abs(got_db - true_db))
    assert max_db_err < 0.05


def test_quantize_adc_12bit_msb_aligned_clipping() -> None:
    iq = np.array([0.0 + 0.0j, 1.5 - 1.5j, -0.5 + 0.25j], dtype=np.complex128)
    qi, qq = quantize_adc(iq, adc_bits=12, align_msb=True)
    # 12-bit max = 2047, << 4 = 32752 (symmetric clipping, no wraparound)
    assert qi[0] == 0 and qq[0] == 0
    assert qi[1] == 2047 << 4 and qq[1] == -(2047 << 4)
    assert (qi[2] & 0xF) == 0 and (qq[2] & 0xF) == 0
