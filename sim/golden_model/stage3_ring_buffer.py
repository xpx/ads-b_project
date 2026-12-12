"""Stage 3: Elastic 16-bit I/Q Ring Buffer & Safe Trigger FIFO.

Models the exact memory geometry and overwrite safety invariants from doc/fpga_architecture.md §2:
- 16,384 x 32-bit (configurable 8,192 for BRAM-Opt A/B) circular buffer of post-Stage-0 Q1.15 IQ.
- Monotonic 48-bit sample counter incremented strictly per valid input sample.
- Non-blocking 64-entry Trigger FIFO (never backpressures Stages 1-2; increments stat_dropped_fifo_full).
- Pre-pop stale guard: drops triggers where (sample_cnt - start_sample_cnt) >= (ring_depth - 256).
- Live Pass-2 overrun check: flags stat_ring_overrun if buffer wraps over active read window.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from .config import CoreParams
from .fixed_point import IntArray
from .stage2_detector import DetectionTrigger


@dataclass
class Stage3Stats:
    """Sticky/monotonic accounting counters exposed via CSR."""

    triggers_received: int = 0
    triggers_served: int = 0
    dropped_fifo_full: int = 0
    dropped_stale: int = 0
    ring_overrun: int = 0


class Stage3RingBuffer:
    """Bit-accurate elastic IQ ring buffer with real-time Stage 4+5 pacing & stale guard."""

    def __init__(self, core: CoreParams) -> None:
        self.core = core
        self.depth = core.ring_depth
        if self.depth & (self.depth - 1) != 0:
            raise ValueError(f"ring_depth must be a power of 2, got {self.depth}")
        self.addr_mask = self.depth - 1
        self.buf_i: IntArray = np.zeros(self.depth, dtype=np.int64)
        self.buf_q: IntArray = np.zeros(self.depth, dtype=np.int64)
        self.sample_cnt: int = 0
        self.trig_fifo: deque[DetectionTrigger] = deque()
        self.busy_until_sample: int = 0
        self.stats = Stage3Stats()

    def reset(self) -> None:
        self.buf_i.fill(0)
        self.buf_q.fill(0)
        self.sample_cnt = 0
        self.trig_fifo.clear()
        self.busy_until_sample = 0
        self.stats = Stage3Stats()

    def write_samples(self, iq_i: IntArray, iq_q: IntArray) -> None:
        """Write a contiguous block of Q1.15 samples into the circular ring buffer."""
        n = len(iq_i)
        if n == 0:
            return
        start = self.sample_cnt & self.addr_mask
        if n >= self.depth:
            # Only the last `depth` samples remain in the ring
            offset = (self.sample_cnt + n - self.depth) & self.addr_mask
            tail_i = iq_i[-self.depth :]
            tail_q = iq_q[-self.depth :]
            first = self.depth - offset
            self.buf_i[offset:] = tail_i[:first]
            self.buf_q[offset:] = tail_q[:first]
            if first < self.depth:
                self.buf_i[:offset] = tail_i[first:]
                self.buf_q[:offset] = tail_q[first:]
        elif start + n <= self.depth:
            self.buf_i[start : start + n] = iq_i
            self.buf_q[start : start + n] = iq_q
        else:
            first = self.depth - start
            self.buf_i[start:] = iq_i[:first]
            self.buf_q[start:] = iq_q[:first]
            rem = n - first
            self.buf_i[:rem] = iq_i[first:]
            self.buf_q[:rem] = iq_q[first:]
        self.sample_cnt += n

    def push_trigger(self, trig: DetectionTrigger) -> bool:
        """Attempt non-blocking push into the 64-entry Trigger FIFO."""
        self.stats.triggers_received += 1
        if len(self.trig_fifo) >= self.core.trig_fifo_depth:
            self.stats.dropped_fifo_full += 1
            return False
        self.trig_fifo.append(trig)
        return True

    def pop_and_read_window(
        self,
        current_sample_cnt: int | None = None,
    ) -> tuple[DetectionTrigger, IntArray, IntArray] | None:
        """Pop the next non-stale trigger ready to be serviced and read its 1,160-sample window.

        Models real-time Stage 4+5 service pacing (`~148` input samples @ 128 MHz) and checks
        both pre-pop stale age and live Pass-2 ring overwrite hazards.
        """
        now = self.sample_cnt if current_sample_cnt is None else current_sample_cnt
        win_len = self.core.stage4_samples
        max_age = self.depth - self.core.ring_stale_margin
        svc_samples = self.core.stage4_5_sample_latency

        while self.trig_fifo:
            trig = self.trig_fifo[0]
            # Wait until trigger has arrived AND Stage 4+5 is idle AND all 1,160 samples exist
            service_start = max(trig.emit_sample_cnt, self.busy_until_sample)
            needed_end = trig.start_sample_cnt + win_len
            if now < max(service_start, needed_end):
                return None

            self.trig_fifo.popleft()

            # Pre-pop stale guard (1-cycle drop in hardware)
            age_at_start = service_start - trig.start_sample_cnt
            if age_at_start >= max_age:
                self.stats.dropped_stale += 1
                continue

            # Live Pass-2 overrun check: by end of Stage 4 Pass 2 (~service_start + svc_samples),
            # write pointer must not have wrapped over trig.start_sample_cnt
            age_at_end = (service_start + svc_samples) - trig.start_sample_cnt
            if age_at_end >= self.depth:
                self.stats.ring_overrun += 1
                self.busy_until_sample = service_start + svc_samples
                continue

            # Verify window is currently still intact in our buffer snapshot
            if (self.sample_cnt - trig.start_sample_cnt) > self.depth:
                self.stats.dropped_stale += 1
                continue

            # Read 1,160 contiguous samples wrapping around ring depth
            rd_start = trig.start_sample_cnt & self.addr_mask
            if rd_start + win_len <= self.depth:
                w_i = self.buf_i[rd_start : rd_start + win_len].copy()
                w_q = self.buf_q[rd_start : rd_start + win_len].copy()
            else:
                first = self.depth - rd_start
                rem = win_len - first
                w_i = np.concatenate([self.buf_i[rd_start:], self.buf_i[:rem]])
                w_q = np.concatenate([self.buf_q[rd_start:], self.buf_q[:rem]])

            self.busy_until_sample = service_start + svc_samples
            self.stats.triggers_served += 1
            return trig, w_i, w_q

        return None
