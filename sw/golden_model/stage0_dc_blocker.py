"""Stage 0: Gated Digital DC Blocker for Zero-IF SDR protection.

Tracks slow baseband DC offset only on quiet/near-noise-floor samples
(|I| + |Q| < dc_gate_thresh) so strong bursts near 0 Hz never bias the estimate.
Applies symmetric saturation to Q1.15 after DC subtraction.
"""

from __future__ import annotations

import numpy as np

from .config import RuntimeCsr
from .fixed_point import IntArray, round_convergent_shift, sat_signed


class Stage0DcBlocker:
    """Bit-accurate gated first-order leaky DC blocker."""

    def __init__(self, csr: RuntimeCsr) -> None:
        self.csr = csr
        self.acc_shift = csr.dc_alpha_shift + 4  # extra 4 sub-LSB guard bits in accumulator
        self.dc_acc_i: int = 0
        self.dc_acc_q: int = 0

    def reset(self) -> None:
        self.dc_acc_i = 0
        self.dc_acc_q = 0

    def process_block(self, iq_i: IntArray, iq_q: IntArray) -> tuple[IntArray, IntArray]:
        """Process a block of Q1.15 signed I/Q samples bit-accurately."""
        in_i = np.asarray(iq_i, dtype=np.int64)
        in_q = np.asarray(iq_q, dtype=np.int64)
        if not self.csr.enable_dc_blocker:
            return sat_signed(in_i, 16), sat_signed(in_q, 16)

        n = in_i.shape[0]
        out_i = np.empty(n, dtype=np.int64)
        out_q = np.empty(n, dtype=np.int64)

        alpha_shift = self.csr.dc_alpha_shift
        acc_shift = self.acc_shift
        gate = self.csr.dc_gate_thresh
        acc_i = self.dc_acc_i
        acc_q = self.dc_acc_q
        acc_max = (1 << (15 + acc_shift)) - 1

        # Sample-accurate loop (operates on Python ints for exact state evolution)
        in_i_list = in_i.tolist()
        in_q_list = in_q.tolist()
        out_i_list = [0] * n
        out_q_list = [0] * n
        half = 1 << (acc_shift - 1)
        mask = (1 << acc_shift) - 1

        for idx in range(n):
            xi = in_i_list[idx]
            xq = in_q_list[idx]
            # Convergent round DC estimate from accumulator to Q1.15
            dc_i = (acc_i + half) >> acc_shift
            if (acc_i & mask) == half:
                dc_i &= ~1
            dc_q = (acc_q + half) >> acc_shift
            if (acc_q & mask) == half:
                dc_q &= ~1

            yi = xi - dc_i
            yq = xq - dc_q
            if yi > 32767:
                yi = 32767
            elif yi < -32767:
                yi = -32767
            if yq > 32767:
                yq = 32767
            elif yq < -32767:
                yq = -32767
            out_i_list[idx] = yi
            out_q_list[idx] = yq

            # Update leaky integrator only when input magnitude is below quiet gate
            mag = (xi if xi >= 0 else -xi) + (xq if xq >= 0 else -xq)
            if mag < gate:
                # acc += ((x << acc_shift) - acc) >> alpha_shift
                err_i = (xi << acc_shift) - acc_i
                err_q = (xq << acc_shift) - acc_q
                acc_i += err_i >> alpha_shift
                acc_q += err_q >> alpha_shift
                if acc_i > acc_max:
                    acc_i = acc_max
                elif acc_i < -acc_max:
                    acc_i = -acc_max
                if acc_q > acc_max:
                    acc_q = acc_max
                elif acc_q < -acc_max:
                    acc_q = -acc_max

        self.dc_acc_i = acc_i
        self.dc_acc_q = acc_q
        out_i[:] = out_i_list
        out_q[:] = out_q_list
        return out_i, out_q

    @property
    def dc_estimate_q1_15(self) -> tuple[int, int]:
        return (
            round_convergent_shift(self.dc_acc_i, self.acc_shift),
            round_convergent_shift(self.dc_acc_q, self.acc_shift),
        )
