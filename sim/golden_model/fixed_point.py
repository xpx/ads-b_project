"""Bit-accurate fixed-point arithmetic primitives enforcing <=18x18 cross-vendor DSP rules.

All primitives operate on exact integers (Python int or NumPy int64 arrays) to match
SpinalHDL hardware bit-for-bit:
- Symmetric saturation: [-(2^(W-1)-1), +(2^(W-1)-1)]
- Convergent rounding (ROUNDTOEVEN): round half to nearest even integer
- Strict <=18-bit signed multiplier operand checks (ECP5 / Cyclone / PolarFire / Xilinx)
- Exact hardware CLZ, E6M12 log-float compression, and 16-segment PWL log2 (Q8.8)
"""

from __future__ import annotations

import math
from typing import overload

import numpy as np
from numpy.typing import NDArray

IntArray = NDArray[np.int64]

# Precomputed 16-segment piecewise-linear LUT for log2(1 + i/16) in Q0.12 (0..4096)
_PWL_LOG2_LUT: tuple[int, ...] = tuple(
    round(math.log2(1.0 + i / 16.0) * 4096) for i in range(17)
)

# 10 * log10(2) = 3.010299956639812 in Q2.14 (16-bit unsigned)
_TEN_LOG10_2_Q2_14: int = round(10.0 * math.log10(2.0) * (1 << 14))  # 49321


@overload
def sat_signed(x: int, bits: int) -> int: ...


@overload
def sat_signed(x: IntArray, bits: int) -> IntArray: ...


def sat_signed(x: int | IntArray, bits: int) -> int | IntArray:
    """Symmetric signed saturation to [-(2^(bits-1)-1), +(2^(bits-1)-1)]."""
    max_val = (1 << (bits - 1)) - 1
    min_val = -max_val
    if isinstance(x, np.ndarray):
        return np.clip(x, min_val, max_val).astype(np.int64, copy=False)
    if x > max_val:
        return max_val
    if x < min_val:
        return min_val
    return int(x)


@overload
def sat_unsigned(x: int, bits: int) -> int: ...


@overload
def sat_unsigned(x: IntArray, bits: int) -> IntArray: ...


def sat_unsigned(x: int | IntArray, bits: int) -> int | IntArray:
    """Unsigned saturation to [0, 2^bits - 1]."""
    max_val = (1 << bits) - 1
    if isinstance(x, np.ndarray):
        return np.clip(x, 0, max_val).astype(np.int64, copy=False)
    if x < 0:
        return 0
    if x > max_val:
        return max_val
    return int(x)


@overload
def round_convergent_shift(x: int, shift: int) -> int: ...


@overload
def round_convergent_shift(x: IntArray, shift: int) -> IntArray: ...


def round_convergent_shift(x: int | IntArray, shift: int) -> int | IntArray:
    """Exact two's-complement round-to-nearest-even (ROUNDTOEVEN) arithmetic right shift."""
    if shift <= 0:
        return x if isinstance(x, np.ndarray) else int(x)
    half = 1 << (shift - 1)
    mask = (1 << shift) - 1
    if isinstance(x, np.ndarray):
        x64 = x.astype(np.int64, copy=False)
        y = (x64 + half) >> shift
        is_tie = (x64 & mask) == half
        return np.where(is_tie, y & ~1, y)
    y = (x + half) >> shift
    if (x & mask) == half:
        y &= ~1
    return int(y)


@overload
def dsp_mul18(a: int, b: int) -> int: ...


@overload
def dsp_mul18(a: IntArray, b: IntArray | int) -> IntArray: ...


def dsp_mul18(a: int | IntArray, b: int | IntArray) -> int | IntArray:
    """Signed <=18x18 multiplier with strict operand width assertion."""
    lo = -(1 << 17)
    hi = (1 << 17) - 1
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        aa = np.asarray(a, dtype=np.int64)
        bb = np.asarray(b, dtype=np.int64)
        if np.any((aa < lo) | (aa > hi)):
            raise ValueError(
                f"dsp_mul18 operand 'a' out of signed 18-bit range: [{aa.min()}, {aa.max()}]"
            )
        if np.any((bb < lo) | (bb > hi)):
            raise ValueError(
                f"dsp_mul18 operand 'b' out of signed 18-bit range: [{bb.min()}, {bb.max()}]"
            )
        return aa * bb
    if not (lo <= a <= hi):
        raise ValueError(f"dsp_mul18 operand 'a' out of signed 18-bit range: {a}")
    if not (lo <= b <= hi):
        raise ValueError(f"dsp_mul18 operand 'b' out of signed 18-bit range: {b}")
    return int(a) * int(b)


def complex_mul18(
    ar: int | IntArray,
    ai: int | IntArray,
    br: int | IntArray,
    bi: int | IntArray,
    shift: int,
    out_bits: int = 18,
) -> tuple[int | IntArray, int | IntArray]:
    """Standard 4-multiplier complex multiply (<=18x18) with convergent round and sym. sat."""
    re_full = dsp_mul18(ar, br) - dsp_mul18(ai, bi)
    im_full = dsp_mul18(ar, bi) + dsp_mul18(ai, br)
    re = sat_signed(round_convergent_shift(re_full, shift), out_bits)
    im = sat_signed(round_convergent_shift(im_full, shift), out_bits)
    return re, im


def clz_u(val: int, width: int) -> int:
    """Count leading zeros of an unsigned integer of bit-width `width`."""
    if val <= 0:
        return width
    bl = int(val).bit_length()
    return max(0, width - bl)


def pack_e6m12(u36: int) -> int:
    """Pack unsigned 36-bit power value into 18-bit E6M12 floating format."""
    if u36 <= 0:
        return 0
    if u36 >= (1 << 36):
        u36 = (1 << 36) - 1
    if u36 < 4096:
        return int(u36)  # exp = 0, exact subnormal
    msb = int(u36).bit_length() - 1  # 12..35
    exp = msb - 11  # 1..24 (fits in 6 bits)
    mant = (int(u36) >> exp) & 0xFFF  # 12 bits, bit 11 == 1
    return (exp << 12) | mant


def unpack_e6m12(code: int) -> int:
    """Unpack 18-bit E6M12 code back to approximate unsigned 36-bit integer."""
    exp = (code >> 12) & 0x3F
    mant = code & 0xFFF
    return mant << exp


def pwl_log2_q8_8(u: int) -> int:
    """Hardware-accurate 16-segment piecewise-linear log2(u) in signed Q8.8 bits.

    Input `u` is a positive unsigned integer (up to 64-bit).
    Returns `round(log2(u) * 256)` with < 0.002 bits (~0.006 dB) max error.
    """
    if u <= 0:
        return -(1 << 15) + 1
    k = int(u).bit_length() - 1  # floor(log2(u))
    # Align fractional bits below MSB into 12-bit fractional field [0, 4096)
    frac12 = ((int(u) >> (k - 12)) if k >= 12 else (int(u) << (12 - k))) & 0xFFF
    seg = frac12 >> 8  # top 4 bits: 0..15
    sub = frac12 & 0xFF  # lower 8 bits: 0..255
    y0 = _PWL_LOG2_LUT[seg]
    y1 = _PWL_LOG2_LUT[seg + 1]
    frac_q0_12 = y0 + (((y1 - y0) * sub + 128) >> 8)
    # Convert Q8.12 -> Q8.8
    log2_q8_8 = (k << 8) + round_convergent_shift(frac_q0_12, 4)
    return int(log2_q8_8)


def log2_q8_8_to_db_q8_8(log2_q8_8: int) -> int:
    """Convert log2 value in Q8.8 to 10*log10(x) dB in signed Q8.8."""
    # Q8.8 * Q2.14 -> Q10.22 -> shift 14 -> Q8.8
    prod = int(log2_q8_8) * _TEN_LOG10_2_Q2_14
    return sat_signed(round_convergent_shift(prod, 14), 16)


def quantize_adc(
    iq_cf32: NDArray[np.complexfloating],
    adc_bits: int = 12,
    align_msb: bool = True,
) -> tuple[IntArray, IntArray]:
    """Quantize normalized complex float IQ (full scale = 1.0) to Q1.15 signed int64 arrays.

    Models an `adc_bits` signed ADC with symmetric full-scale saturation (never wraparound),
    then optionally MSB-aligns into Q1.15 (<< (16 - adc_bits)), matching doc/fpga_architecture.md.
    """
    if not (8 <= adc_bits <= 16):
        raise ValueError(f"adc_bits must be in [8, 16], got {adc_bits}")
    adc_max = (1 << (adc_bits - 1)) - 1
    re_q = np.rint(np.real(iq_cf32) * adc_max).astype(np.int64)
    im_q = np.rint(np.imag(iq_cf32) * adc_max).astype(np.int64)
    re_q = sat_signed(re_q, adc_bits)
    im_q = sat_signed(im_q, adc_bits)
    if align_msb and adc_bits < 16:
        shift = 16 - adc_bits
        re_q = re_q << shift
        im_q = im_q << shift
    return re_q, im_q
