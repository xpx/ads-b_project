"""Stage 1: Continuous 896-Point Overlapped FFT Front-End (2x Sub-Bin, 1,792 Bins).

Implements the exact fixed-point architecture from doc/fpga_architecture.md §2 & §2.1:
1. Quarter-wave 512x18 Q1.17 pre-twiddle ROM (W_1792^{n*p}, phase acc mod 1792).
2. 128-pt Radix-2^2 DIF SDF FFT (3x R2^2 pairs + 1 trailing R2):
   - W_128 and W_32 <=18x18 4-mult complex multipliers
   - W_8 constant sqrt(2)/2 CSD shift-add (0 DSPs)
   - Q2.16 internal precision with convergent /2 on 6 of 7 stages (/64 total)
   - Symmetric saturation throughout
3. 8-bank 2048x36 natural-order SDP ring (1-hop = 16 us pipeline latency):
   - Writes bank[m % 8] at wr_addr = 14 * bitrev7(q) + p
   - Reads the other 7 completed banks sequentially rd_addr = 0..1791
4. Conjugate / anti-conjugate 7-tap combine (12 real 18x18 mults/bin):
   - s_p = +1 for even p, -1 for odd p
   - Convergent (A +- s_p C) >>> 1 pre-adders keeping all mult inputs strictly <=18-bit
   - Outputs Q5.16 (21-bit) and scaled 18-bit (Q4.14) for Stage 2 Mag^2
"""

from __future__ import annotations

import math

import numpy as np

from .config import CoreParams
from .fixed_point import (
    IntArray,
    complex_mul18,
    dsp_mul18,
    round_convergent_shift,
    sat_signed,
)

# Precomputed 7-bit bit-reversal table
BITREV7: IntArray = np.array(
    [int(f"{i:07b}"[::-1], 2) for i in range(128)],
    dtype=np.int64,
)

# Quarter-wave ROM for N_ZP = 1792 (1792 / 4 = 448 <= 512 entries, Q1.17 signed 18-bit)
# Stores cos(2*pi*i/1792) in Q1.17, padded to 512 entries for BRAM power-of-2 depth
QUARTER_PERIOD = 448
PRETWIDDLE_QWAVE_ROM: IntArray = np.array(
    [
        sat_signed(round(math.cos(2.0 * math.pi * i / 1792.0) * (1 << 17)), 18)
        if i <= QUARTER_PERIOD
        else 0
        for i in range(512)
    ],
    dtype=np.int64,
)


def lookup_qwave_twiddle_1792(phi: IntArray) -> tuple[IntArray, IntArray]:
    """Reconstruct W_1792^phi = cos(2*pi*phi/1792) - j*sin(2*pi*phi/1792) in Q1.17 from 512x18 ROM."""
    p = np.asarray(phi, dtype=np.int64) % 1792
    q = p // QUARTER_PERIOD  # quadrant 0, 1, 2, 3
    r = p % QUARTER_PERIOD  # 0..447
    rom = PRETWIDDLE_QWAVE_ROM

    # cos(theta)
    cos_v = np.where(
        q == 0,
        rom[r],
        np.where(
            q == 1,
            -rom[QUARTER_PERIOD - r],
            np.where(q == 2, -rom[r], rom[QUARTER_PERIOD - r]),
        ),
    )
    # sin(theta) = cos(pi/2 - theta)
    sin_v = np.where(
        q == 0,
        rom[QUARTER_PERIOD - r],
        np.where(
            q == 1,
            rom[r],
            np.where(q == 2, -rom[QUARTER_PERIOD - r], -rom[r]),
        ),
    )
    # W_1792^phi = cos - j*sin
    return cos_v.astype(np.int64), (-sin_v).astype(np.int64)


def _build_pretwiddle_tables() -> tuple[IntArray, IntArray]:
    """Precompute W_1792^{n*p} for p in 0..13, n in 0..127 directly from the quarter-wave ROM."""
    p_idx = np.arange(14, dtype=np.int64)[:, None]
    n_idx = np.arange(128, dtype=np.int64)[None, :]
    phi = (p_idx * n_idx) % 1792
    return lookup_qwave_twiddle_1792(phi)


_PRETWIDDLE_RE, _PRETWIDDLE_IM = _build_pretwiddle_tables()


def _build_sdf_twiddles(n_stage: int) -> tuple[IntArray, IntArray]:
    """Build Radix-2^2 DIF twiddle table W_{n_stage}^{(k1 + 2*k2) * n3} in Q1.17 (18-bit)."""
    quarter = n_stage // 4
    re = np.zeros(n_stage, dtype=np.int64)
    im = np.zeros(n_stage, dtype=np.int64)
    # Quarter layout in Radix-2^2 DIF:
    # q0 (k1=0,k2=0): mult 0
    # q1 (k1=0,k2=1): mult 2
    # q2 (k1=1,k2=0): mult 1
    # q3 (k1=1,k2=1): mult 3
    mults = (0, 2, 1, 3)
    for q_idx, m in enumerate(mults):
        for n3 in range(quarter):
            angle = -2.0 * math.pi * (m * n3) / n_stage
            re[q_idx * quarter + n3] = sat_signed(round(math.cos(angle) * (1 << 17)), 18)
            im[q_idx * quarter + n3] = sat_signed(round(math.sin(angle) * (1 << 17)), 18)
    return re, im


_TW128_RE, _TW128_IM = _build_sdf_twiddles(128)
_TW32_RE, _TW32_IM = _build_sdf_twiddles(32)


def csd_mul_inv_sqrt2(x: IntArray) -> IntArray:
    """0-DSP shift-add approximation of x * (sqrt(2)/2) exact to 17 fractional bits.

    sqrt(2)/2 = 0.7071067811865476
    round(sqrt(2)/2 * 2^17) = 92682 = 2^16 + 2^14 + 2^13 + 2^11 + 2^9 + 2^3 + 2^1 (6 additions).
    """
    x64 = np.asarray(x, dtype=np.int64)
    # Exact binary decomposition of 92682:
    # 65536 + 16384 + 8192 + 2048 + 512 + 8 + 2 = 92682
    acc = (
        (x64 << 16)
        + (x64 << 14)
        + (x64 << 13)
        + (x64 << 11)
        + (x64 << 9)
        + (x64 << 3)
        + (x64 << 1)
    )
    return sat_signed(round_convergent_shift(acc, 17), 18)


def _r22_pair_vec(
    re: IntArray,
    im: IntArray,
    group_size: int,
    scale_bf1: bool,
    tw_mode: str,
) -> tuple[IntArray, IntArray]:
    """Execute one Radix-2^2 DIF butterfly pair (BF2I + -j + BF2II + twiddle) on last axis."""
    orig_shape = re.shape
    re_g = re.reshape(*orig_shape[:-1], -1, group_size)
    im_g = im.reshape(*orig_shape[:-1], -1, group_size)
    half = group_size // 2
    quarter = group_size // 4

    # Stage A: BF2I (stride = half)
    a_re = re_g[..., :half]
    a_im = im_g[..., :half]
    b_re = re_g[..., half:]
    b_im = im_g[..., half:]

    if scale_bf1:
        s0_hi_re = sat_signed(round_convergent_shift(a_re + b_re, 1), 18)
        s0_hi_im = sat_signed(round_convergent_shift(a_im + b_im, 1), 18)
        s0_lo_re = sat_signed(round_convergent_shift(a_re - b_re, 1), 18)
        s0_lo_im = sat_signed(round_convergent_shift(a_im - b_im, 1), 18)
    else:
        s0_hi_re = sat_signed(a_re + b_re, 18)
        s0_hi_im = sat_signed(a_im + b_im, 18)
        s0_lo_re = sat_signed(a_re - b_re, 18)
        s0_lo_im = sat_signed(a_im - b_im, 18)

    # Trivial -j multiplication on second half of lower branch (k1=1, n2=1):
    # -j * (r + j*i) = i - j*r
    q0_re, q0_im = s0_hi_re[..., :quarter], s0_hi_im[..., :quarter]
    q1_re, q1_im = s0_hi_re[..., quarter:], s0_hi_im[..., quarter:]
    q2_re, q2_im = s0_lo_re[..., :quarter], s0_lo_im[..., :quarter]
    q3_re_raw, q3_im_raw = s0_lo_re[..., quarter:], s0_lo_im[..., quarter:]
    q3_re = q3_im_raw
    q3_im = -q3_re_raw

    # Stage B: BF2II (stride = quarter), always convergent /2
    out_q0_re = sat_signed(round_convergent_shift(q0_re + q1_re, 1), 18)
    out_q0_im = sat_signed(round_convergent_shift(q0_im + q1_im, 1), 18)
    out_q1_re = sat_signed(round_convergent_shift(q0_re - q1_re, 1), 18)
    out_q1_im = sat_signed(round_convergent_shift(q0_im - q1_im, 1), 18)
    out_q2_re = sat_signed(round_convergent_shift(q2_re + q3_re, 1), 18)
    out_q2_im = sat_signed(round_convergent_shift(q2_im + q3_im, 1), 18)
    out_q3_re = sat_signed(round_convergent_shift(q2_re - q3_re, 1), 18)
    out_q3_im = sat_signed(round_convergent_shift(q2_im - q3_im, 1), 18)

    # Apply twiddle
    if tw_mode == "w128":
        out_re = np.concatenate([out_q0_re, out_q1_re, out_q2_re, out_q3_re], axis=-1)
        out_im = np.concatenate([out_q0_im, out_q1_im, out_q2_im, out_q3_im], axis=-1)
        out_re, out_im = complex_mul18(out_re, out_im, _TW128_RE, _TW128_IM, shift=17, out_bits=18)
    elif tw_mode == "w32":
        out_re = np.concatenate([out_q0_re, out_q1_re, out_q2_re, out_q3_re], axis=-1)
        out_im = np.concatenate([out_q0_im, out_q1_im, out_q2_im, out_q3_im], axis=-1)
        out_re, out_im = complex_mul18(out_re, out_im, _TW32_RE, _TW32_IM, shift=17, out_bits=18)
    elif tw_mode == "w8_csd":
        # quarter == 2: n3=0 has twiddle 1; n3=1 has W_8^{0,2,1,3}
        # q0: W_8^0 = 1 (unchanged)
        # q1[..., 1]: W_8^2 = -j -> (im, -re)
        q1_1_re = out_q1_im[..., 1:2]
        q1_1_im = -out_q1_re[..., 1:2]
        out_q1_re = np.concatenate([out_q1_re[..., 0:1], q1_1_re], axis=-1)
        out_q1_im = np.concatenate([out_q1_im[..., 0:1], q1_1_im], axis=-1)

        # q2[..., 1]: W_8^1 = sqrt(2)/2 * (1 - j) -> ((r + i)*inv_s2, (i - r)*inv_s2)
        # Scale sum/diff via CSD directly (note: (r+i) could reach 19 bits, so apply CSD to r,i separately!)
        r2 = out_q2_re[..., 1:2]
        i2 = out_q2_im[..., 1:2]
        r2_s = csd_mul_inv_sqrt2(r2)
        i2_s = csd_mul_inv_sqrt2(i2)
        q2_1_re = sat_signed(r2_s + i2_s, 18)
        q2_1_im = sat_signed(i2_s - r2_s, 18)
        out_q2_re = np.concatenate([out_q2_re[..., 0:1], q2_1_re], axis=-1)
        out_q2_im = np.concatenate([out_q2_im[..., 0:1], q2_1_im], axis=-1)

        # q3[..., 1]: W_8^3 = sqrt(2)/2 * (-1 - j) -> ((i - r)*inv_s2, (-r - i)*inv_s2)
        r3 = out_q3_re[..., 1:2]
        i3 = out_q3_im[..., 1:2]
        r3_s = csd_mul_inv_sqrt2(r3)
        i3_s = csd_mul_inv_sqrt2(i3)
        q3_1_re = sat_signed(i3_s - r3_s, 18)
        q3_1_im = sat_signed(-r3_s - i3_s, 18)
        out_q3_re = np.concatenate([out_q3_re[..., 0:1], q3_1_re], axis=-1)
        out_q3_im = np.concatenate([out_q3_im[..., 0:1], q3_1_im], axis=-1)

        out_re = np.concatenate([out_q0_re, out_q1_re, out_q2_re, out_q3_re], axis=-1)
        out_im = np.concatenate([out_q0_im, out_q1_im, out_q2_im, out_q3_im], axis=-1)
    else:
        raise ValueError(f"Unknown tw_mode: {tw_mode}")

    return out_re.reshape(orig_shape), out_im.reshape(orig_shape)


def sdf_fft_128_vec(re_in: IntArray, im_in: IntArray) -> tuple[IntArray, IntArray]:
    """Bit-accurate 128-pt Radix-2^2 DIF SDF FFT on Q2.16 (18-bit) input (last axis = 128).

    Returns bit-reversed outputs of shape (..., 128) in Q2.16 (total internal scaling /64).
    """
    re = sat_signed(np.asarray(re_in, dtype=np.int64), 18)
    im = sat_signed(np.asarray(im_in, dtype=np.int64), 18)
    # Pair 0 (N=128): Stage 0 no /2, Stage 1 /2, W_128
    re, im = _r22_pair_vec(re, im, group_size=128, scale_bf1=False, tw_mode="w128")
    # Pair 1 (N=32): Stage 2 /2, Stage 3 /2, W_32
    re, im = _r22_pair_vec(re, im, group_size=32, scale_bf1=True, tw_mode="w32")
    # Pair 2 (N=8): Stage 4 /2, Stage 5 /2, W_8 CSD
    re, im = _r22_pair_vec(re, im, group_size=8, scale_bf1=True, tw_mode="w8_csd")
    # Trailing Radix-2 (N=2): Stage 6 /2
    orig_shape = re.shape
    re_2 = re.reshape(*orig_shape[:-1], 64, 2)
    im_2 = im.reshape(*orig_shape[:-1], 64, 2)
    s_re = sat_signed(round_convergent_shift(re_2[..., 0] + re_2[..., 1], 1), 18)
    s_im = sat_signed(round_convergent_shift(im_2[..., 0] + im_2[..., 1], 1), 18)
    d_re = sat_signed(round_convergent_shift(re_2[..., 0] - re_2[..., 1], 1), 18)
    d_im = sat_signed(round_convergent_shift(im_2[..., 0] - im_2[..., 1], 1), 18)
    out_re = np.stack([s_re, d_re], axis=-1).reshape(orig_shape)
    out_im = np.stack([s_im, d_im], axis=-1).reshape(orig_shape)
    return out_re, out_im


def sdf_fft_128_scalar(re_in: list[int], im_in: list[int]) -> tuple[list[int], list[int]]:
    """Explicit sample-by-sample SDF shift-register reference model for bit-identity unit tests."""
    assert len(re_in) == 128 and len(im_in) == 128

    def bf2_stage(
        xr: list[int],
        xi: list[int],
        delay: int,
        scale_div2: bool,
        neg_j_quarter: bool = False,
    ) -> tuple[list[int], list[int]]:
        """Single SDF delay-feedback butterfly stage (exact hardware shift-register order)."""
        yr = [0] * 128
        yi = [0] * 128
        buf_r = [0] * delay
        buf_i = [0] * delay
        # Process in blocks of 2*delay
        for base in range(0, 128, 2 * delay):
            # First `delay` cycles: fill shift register
            for k in range(delay):
                buf_r[k] = xr[base + k]
                buf_i[k] = xi[base + k]
            # Next `delay` cycles: butterfly with incoming sample; output sum, store diff
            for k in range(delay):
                ar, ai = buf_r[k], buf_i[k]
                br, bi = xr[base + delay + k], xi[base + delay + k]
                if neg_j_quarter and (base // (2 * delay)) % 2 == 1:
                    # Apply -j to incoming second half of odd blocks (k1=1)
                    br, bi = bi, -br
                sr, si = ar + br, ai + bi
                dr, di = ar - br, ai - bi
                if scale_div2:
                    sr = round_convergent_shift(sr, 1)
                    si = round_convergent_shift(si, 1)
                    dr = round_convergent_shift(dr, 1)
                    di = round_convergent_shift(di, 1)
                yr[base + k] = sat_signed(sr, 18)
                yi[base + k] = sat_signed(si, 18)
                buf_r[k] = sat_signed(dr, 18)
                buf_i[k] = sat_signed(di, 18)
            # Drain diff from shift register
            for k in range(delay):
                yr[base + delay + k] = buf_r[k]
                yi[base + delay + k] = buf_i[k]
        return yr, yi

    xr = [sat_signed(v, 18) for v in re_in]
    xi = [sat_signed(v, 18) for v in im_in]

    # Pair 0 (N=128)
    xr, xi = bf2_stage(xr, xi, delay=64, scale_div2=False)
    xr, xi = bf2_stage(xr, xi, delay=32, scale_div2=True, neg_j_quarter=True)
    for idx in range(128):
        r, i = complex_mul18(
            xr[idx], xi[idx], int(_TW128_RE[idx]), int(_TW128_IM[idx]), shift=17, out_bits=18
        )
        xr[idx], xi[idx] = int(r), int(i)

    # Pair 1 (N=32)
    xr, xi = bf2_stage(xr, xi, delay=16, scale_div2=True)
    xr, xi = bf2_stage(xr, xi, delay=8, scale_div2=True, neg_j_quarter=True)
    for idx in range(128):
        k = idx % 32
        r, i = complex_mul18(
            xr[idx], xi[idx], int(_TW32_RE[k]), int(_TW32_IM[k]), shift=17, out_bits=18
        )
        xr[idx], xi[idx] = int(r), int(i)

    # Pair 2 (N=8)
    xr, xi = bf2_stage(xr, xi, delay=4, scale_div2=True)
    xr, xi = bf2_stage(xr, xi, delay=2, scale_div2=True, neg_j_quarter=True)
    for idx in range(128):
        k = idx % 8
        if k == 3:  # q1, n3=1 -> W_8^2 = -j
            xr[idx], xi[idx] = xi[idx], -xr[idx]
        elif k == 5:  # q2, n3=1 -> W_8^1
            rs = int(csd_mul_inv_sqrt2(np.array([xr[idx]], dtype=np.int64))[0])
            is_ = int(csd_mul_inv_sqrt2(np.array([xi[idx]], dtype=np.int64))[0])
            xr[idx] = sat_signed(rs + is_, 18)
            xi[idx] = sat_signed(is_ - rs, 18)
        elif k == 7:  # q3, n3=1 -> W_8^3
            rs = int(csd_mul_inv_sqrt2(np.array([xr[idx]], dtype=np.int64))[0])
            is_ = int(csd_mul_inv_sqrt2(np.array([xi[idx]], dtype=np.int64))[0])
            xr[idx] = sat_signed(is_ - rs, 18)
            xi[idx] = sat_signed(-rs - is_, 18)

    # Trailing R2 (N=2)
    xr, xi = bf2_stage(xr, xi, delay=1, scale_div2=True)
    return xr, xi


def _build_combine_coeffs() -> tuple[IntArray, IntArray, IntArray]:
    """Precompute W_14^{b*p} = c - j*s (Q1.17) and s_p = (-1)^p for b in {1,2,3}, p in 0..13."""
    p_vals = np.arange(14, dtype=np.int64)
    s_p = np.where((p_vals & 1) == 0, 1, -1).astype(np.int64)
    # Broadcast across all 1,792 natural bins k = 14*q + p
    p_bins = np.arange(1792, dtype=np.int64) % 14
    s_p_bins = s_p[p_bins]

    c_mat = np.zeros((3, 1792), dtype=np.int64)
    s_mat = np.zeros((3, 1792), dtype=np.int64)
    for b_idx, b in enumerate((1, 2, 3)):
        angles = 2.0 * math.pi * (b * p_bins) / 14.0
        c_mat[b_idx] = sat_signed(np.rint(np.cos(angles) * (1 << 17)).astype(np.int64), 18)
        s_mat[b_idx] = sat_signed(np.rint(np.sin(angles) * (1 << 17)).astype(np.int64), 18)
    return c_mat, s_mat, s_p_bins


_COMB_C, _COMB_S, _COMB_SP = _build_combine_coeffs()


class Stage1OverlappedFft:
    """Bit-accurate Stage 1: 14x 128-pt SDF FFT + 8-bank natural-order ring + 7-tap combine."""

    def __init__(self, core: CoreParams) -> None:
        self.core = core
        # 8 banks x 2048 depth (power-of-2 BRAM geometry; active addresses 0..1791)
        self.banks_re: IntArray = np.zeros((8, 2048), dtype=np.int64)
        self.banks_im: IntArray = np.zeros((8, 2048), dtype=np.int64)
        self.hop_idx: int = 0
        # Precompute natural write address map: wr_addr[p, sdf_idx] = 14 * bitrev7(sdf_idx) + p
        p_grid = np.arange(14, dtype=np.int64)[:, None]
        q_grid = BITREV7[None, :]
        self._wr_addr_flat = (14 * q_grid + p_grid).reshape(-1)  # 1,792 unique addresses

    def reset(self) -> None:
        self.banks_re.fill(0)
        self.banks_im.fill(0)
        self.hop_idx = 0

    def compute_hop_128(self, x_re_128: IntArray, x_im_128: IntArray) -> tuple[IntArray, IntArray]:
        """Run 14x pre-twiddled 128-pt SDF FFT passes and scatter into natural order [0..1791]."""
        # x is Q1.15; pre-twiddle is Q1.17 -> product Q2.32 >> 16 = Q2.16 (18-bit)
        pre_re, pre_im = complex_mul18(
            x_re_128[None, :],
            x_im_128[None, :],
            _PRETWIDDLE_RE,
            _PRETWIDDLE_IM,
            shift=16,
            out_bits=18,
        )
        sdf_re, sdf_im = sdf_fft_128_vec(pre_re, pre_im)  # shape (14, 128), bit-reversed q

        nat_re = np.empty(1792, dtype=np.int64)
        nat_im = np.empty(1792, dtype=np.int64)
        nat_re[self._wr_addr_flat] = sdf_re.reshape(-1)
        nat_im[self._wr_addr_flat] = sdf_im.reshape(-1)
        return nat_re, nat_im

    def _combine_7_taps(
        self,
        z_re: IntArray,
        z_im: IntArray,
    ) -> tuple[IntArray, IntArray, IntArray, IntArray]:
        """Conjugate / anti-conjugate 7-tap combine on shape (..., 7, 1792) Q2.16 inputs.

        Returns (comb_re_q5_16, comb_im_q5_16, mag_in_re_18, mag_in_im_18).
        """
        # b = 0 aligned with 0.5 * 2^17 = 2^16 scale of paired terms
        acc_re = z_re[..., 0, :] << 16
        acc_im = z_im[..., 0, :] << 16

        # Pairs (b, 7-b) for b = 1, 2, 3 (12 real 18x18 mults/bin)
        for b_idx, b in enumerate((1, 2, 3)):
            a_r = z_re[..., b, :]
            a_i = z_im[..., b, :]
            c_r = z_re[..., 7 - b, :]
            c_i = z_im[..., 7 - b, :]

            # Convergent (A +- s_p C) >>> 1 keeps all operands strictly <=18-bit signed
            sp_cr = _COMB_SP * c_r
            sp_ci = _COMB_SP * c_i
            u_r = round_convergent_shift(a_r + sp_cr, 1)
            u_i = round_convergent_shift(a_i - sp_ci, 1)
            v_r = round_convergent_shift(a_i + sp_ci, 1)
            v_i = round_convergent_shift(sp_cr - a_r, 1)

            c_tw = _COMB_C[b_idx]
            s_tw = _COMB_S[b_idx]

            acc_re = acc_re + dsp_mul18(u_r, c_tw) + dsp_mul18(u_i, s_tw)
            acc_im = acc_im + dsp_mul18(v_r, c_tw) + dsp_mul18(v_i, s_tw)

        # acc is 0.5 * 2^17 * sum = 2^16 * sum(Q2.16) -> shift 16 gives Q5.16 (21-bit signed)
        comb_re = sat_signed(round_convergent_shift(acc_re, 16), 21)
        comb_im = sat_signed(round_convergent_shift(acc_im, 16), 21)

        # Scale Q5.16 -> 18-bit signed before Stage 2 Mag^2 (18x18 squarers)
        mag_shift = self.core.combine_mag_shift
        mag_re = sat_signed(round_convergent_shift(comb_re, mag_shift), 18)
        mag_im = sat_signed(round_convergent_shift(comb_im, mag_shift), 18)
        return comb_re, comb_im, mag_re, mag_im

    def process_hop(
        self,
        x_re_128: IntArray,
        x_im_128: IntArray,
    ) -> tuple[bool, int, IntArray, IntArray, IntArray, IntArray]:
        """Process one 128-sample hop with exact 8-bank natural-order ring pipelining.

        During hop m:
        - Writes hop m's 128-pt SDF result into bank[m % 8] (no read/write port conflict).
        - Simultaneously reads the 7 completed banks corresponding to hops [m-7 .. m-1].
        Valid 896-sample combined spectrum begins at hop m >= 7 (window start = 128*(m-7)).

        Returns:
            (valid, win_start_sample, comb_re_q5_16, comb_im_q5_16, mag_re_18, mag_im_18)
        """
        m = self.hop_idx
        wr_bank = m & 7

        # Read the 7 completed banks BEFORE overwriting wr_bank (hardware reads the other 7 banks)
        valid = m >= 7
        win_start = 128 * (m - 7)
        if valid:
            rd_banks = [(m - 7 + b) & 7 for b in range(7)]
            z_re = self.banks_re[rd_banks, :1792]
            z_im = self.banks_im[rd_banks, :1792]
            comb_re, comb_im, mag_re, mag_im = self._combine_7_taps(z_re, z_im)
        else:
            zeros = np.zeros(1792, dtype=np.int64)
            comb_re = comb_im = mag_re = mag_im = zeros

        # Compute current hop 128-pt SDF (14 passes) and write to wr_bank in natural order
        nat_re, nat_im = self.compute_hop_128(x_re_128, x_im_128)
        self.banks_re[wr_bank, :1792] = nat_re
        self.banks_im[wr_bank, :1792] = nat_im
        self.hop_idx = m + 1

        return valid, win_start, comb_re, comb_im, mag_re, mag_im

    def process_stream_batch(
        self,
        iq_i: IntArray,
        iq_q: IntArray,
        chunk_hops: int = 128,
    ) -> tuple[IntArray, IntArray, IntArray]:
        """Bit-identical vectorized batch Stage 1 execution for fast Monte Carlo runs.

        Uses the exact same arithmetic and 8-bank 1-hop pipeline delay as `process_hop`,
        returning `(win_starts, mag_re_all, mag_im_all)` for all valid hops.
        """
        n_hops = len(iq_i) // 128
        if n_hops == 0:
            empty = np.zeros((0, 1792), dtype=np.int64)
            return np.zeros(0, dtype=np.int64), empty, empty

        # Compute per-hop natural spectra (bit-identical to compute_hop_128) in memory-friendly chunks
        all_nat_re = np.empty((n_hops, 1792), dtype=np.int64)
        all_nat_im = np.empty((n_hops, 1792), dtype=np.int64)

        x_re_hops = iq_i[: n_hops * 128].reshape(n_hops, 128)
        x_im_hops = iq_q[: n_hops * 128].reshape(n_hops, 128)

        for start in range(0, n_hops, chunk_hops):
            end = min(start + chunk_hops, n_hops)
            xr = x_re_hops[start:end, None, :]  # (C, 1, 128)
            xi = x_im_hops[start:end, None, :]
            pre_re, pre_im = complex_mul18(
                xr, xi, _PRETWIDDLE_RE[None, :, :], _PRETWIDDLE_IM[None, :, :], shift=16, out_bits=18
            )
            sdf_re, sdf_im = sdf_fft_128_vec(pre_re, pre_im)  # (C, 14, 128)
            c_len = end - start
            all_nat_re[start:end, self._wr_addr_flat] = sdf_re.reshape(c_len, 1792)
            all_nat_im[start:end, self._wr_addr_flat] = sdf_im.reshape(c_len, 1792)

        # Update bank state to match sequential execution at end of stream
        start_hop = self.hop_idx
        # History buffer prepending up to 7 previous banks for seamless streaming across calls
        prev_count = min(start_hop, 7)
        hist_re = np.zeros((prev_count + n_hops, 1792), dtype=np.int64)
        hist_im = np.zeros((prev_count + n_hops, 1792), dtype=np.int64)
        for k in range(prev_count):
            b_idx = (start_hop - prev_count + k) & 7
            hist_re[k] = self.banks_re[b_idx, :1792]
            hist_im[k] = self.banks_im[b_idx, :1792]
        hist_re[prev_count:] = all_nat_re
        hist_im[prev_count:] = all_nat_im

        # Persist final 8 banks into self.banks_re/im
        for h in range(max(0, n_hops - 8), n_hops):
            b_idx = (start_hop + h) & 7
            self.banks_re[b_idx, :1792] = all_nat_re[h]
            self.banks_im[b_idx, :1792] = all_nat_im[h]
        self.hop_idx = start_hop + n_hops

        # Valid outputs occur at global hop m >= 7, reading hops [m-7 .. m-1]
        valid_local = [h for h in range(n_hops) if (start_hop + h) >= 7]
        if not valid_local:
            empty = np.zeros((0, 1792), dtype=np.int64)
            return np.zeros(0, dtype=np.int64), empty, empty

        n_valid = len(valid_local)
        win_starts = np.array([128 * (start_hop + h - 7) for h in valid_local], dtype=np.int64)
        mag_re_out = np.empty((n_valid, 1792), dtype=np.int64)
        mag_im_out = np.empty((n_valid, 1792), dtype=np.int64)

        for out_start in range(0, n_valid, chunk_hops):
            out_end = min(out_start + chunk_hops, n_valid)
            c_len = out_end - out_start
            z_re = np.empty((c_len, 7, 1792), dtype=np.int64)
            z_im = np.empty((c_len, 7, 1792), dtype=np.int64)
            for idx_in_chunk, out_i in enumerate(range(out_start, out_end)):
                h = valid_local[out_i]
                end_pos = prev_count + h  # corresponds to global hop m (exclusive -> m-7..m-1)
                z_re[idx_in_chunk] = hist_re[end_pos - 7 : end_pos]
                z_im[idx_in_chunk] = hist_im[end_pos - 7 : end_pos]
            _, _, mr, mi = self._combine_7_taps(z_re, z_im)
            mag_re_out[out_start:out_end] = mr
            mag_im_out[out_start:out_end] = mi

        return win_starts, mag_re_out, mag_im_out
