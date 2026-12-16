"""Top-level bit-accurate fixed-point ADS-B receiver pipeline (Stages 0–6a).

Orchestrates Stages 0–6a with exact streaming timing, optional stage-tap capture for
Step 2 SpinalHDL RTL co-simulation, and real-time Stage 3 FIFO / stale-guard accounting.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from .config import ModelConfig
from .fixed_point import IntArray, quantize_adc
from .stage0_dc_blocker import Stage0DcBlocker
from .stage1_fft import Stage1OverlappedFft
from .stage2_detector import DetectionTrigger, Stage2PeakDetector
from .stage3_ring_buffer import Stage3RingBuffer, Stage3Stats
from .stage4_demod import Stage4CoherentDemod, Stage4Output
from .stage5_decoder import Stage5Decoder
from .stage6a_framing import DecodedFrame, Stage6aFrameSerializer


@dataclass
class PipelineTaps:
    """Optional intermediate stage captures for bit-exact RTL stage verification."""

    stage0_i: IntArray | None = None
    stage0_q: IntArray | None = None
    stage1_win_starts: IntArray | None = None
    stage1_mag_re: IntArray | None = None
    stage1_mag_im: IntArray | None = None
    stage2_triggers: list[DetectionTrigger] = field(default_factory=list)
    stage4_outputs: list[Stage4Output] = field(default_factory=list)


@dataclass
class PipelineResult:
    """Complete output of a golden model run."""

    frames: list[DecodedFrame]
    stats: Stage3Stats
    samples_processed: int
    taps: PipelineTaps | None = None


class AdsbRxGoldenModel:
    """End-to-end bit-accurate fixed-point receiver covering Stages 0–6a."""

    def __init__(self, config: ModelConfig | None = None) -> None:
        self.config = config if config is not None else ModelConfig()
        self.stage0 = Stage0DcBlocker(self.config.csr)
        self.stage1 = Stage1OverlappedFft(self.config.core)
        self.stage2 = Stage2PeakDetector(self.config.core, self.config.csr)
        self.stage3 = Stage3RingBuffer(self.config.core)
        self.stage4 = Stage4CoherentDemod(self.config.core, self.config.csr)
        self.stage5 = Stage5Decoder(self.config.core, self.config.csr)
        self.stage6a = Stage6aFrameSerializer(self.config.core.fs_hz)

    def reset(self) -> None:
        self.stage0.reset()
        self.stage1.reset()
        self.stage2.reset()
        self.stage3.reset()
        self.stage5.reset()
        self.stage6a.reset()

    def process_iq_q15(
        self,
        iq_i: IntArray,
        iq_q: IntArray,
        capture_taps: bool = False,
        chunk_hops: int = 128,
        stream_block_hops: int = 1024,
    ) -> PipelineResult:
        """Process a stream of Q1.15 signed I/Q samples through Stages 0–6a.

        Streams internally in bounded `stream_block_hops` (default 1,024 hops = 16.4 ms) blocks
        so peak memory stays ~55 MB regardless of recording length, while remaining 100%
        bit-identical to single-shot execution and preserving real-time Stage 3 pacing.
        """
        in_i = np.asarray(iq_i, dtype=np.int64)
        in_q = np.asarray(iq_q, dtype=np.int64)
        n_total = len(in_i)
        n_hops = n_total // 128
        n_used = n_hops * 128

        frames: list[DecodedFrame] = []
        taps = PipelineTaps() if capture_taps else None
        tap_s0_i: list[IntArray] = []
        tap_s0_q: list[IntArray] = []
        tap_ws: list[IntArray] = []
        tap_mr: list[IntArray] = []
        tap_mi: list[IntArray] = []

        for h_blk in range(0, n_hops, stream_block_hops):
            h_end = min(h_blk + stream_block_hops, n_hops)
            blk_hops = h_end - h_blk
            s_blk_lo = h_blk * 128
            s_blk_hi = h_end * 128

            # Stage 0: Gated digital DC blocker
            s0_i, s0_q = self.stage0.process_block(in_i[s_blk_lo:s_blk_hi], in_q[s_blk_lo:s_blk_hi])

            # Stage 1: Bit-identical vectorized 896-pt 2x overlapped FFT (preserves 8-bank state)
            win_starts, mag_re_all, mag_im_all = self.stage1.process_stream_batch(
                s0_i, s0_q, chunk_hops=chunk_hops
            )

            base_hop = self.stage3.sample_cnt // 128
            valid_map: dict[int, int] = {}
            for j, ws in enumerate(win_starts.tolist()):
                emit_hop = (ws // 128) + 7
                valid_map[emit_hop - base_hop] = j

            if taps is not None:
                tap_s0_i.append(s0_i)
                tap_s0_q.append(s0_q)
                if len(win_starts) > 0:
                    tap_ws.append(win_starts)
                    tap_mr.append(mag_re_all)
                    tap_mi.append(mag_im_all)

            for h in range(blk_hops):
                s_lo = h * 128
                s_hi = s_lo + 128
                self.stage3.write_samples(s0_i[s_lo:s_hi], s0_q[s_lo:s_hi])

                j = valid_map.get(h)
                if j is not None:
                    trig = self.stage2.process_hop(
                        int(win_starts[j]), mag_re_all[j], mag_im_all[j]
                    )
                    if trig is not None:
                        self.stage3.push_trigger(trig)
                        if taps is not None:
                            taps.stage2_triggers.append(trig)

                while True:
                    popped = self.stage3.pop_and_read_window()
                    if popped is None:
                        break
                    trig_srv, w_i, w_q = popped
                    s4_out = self.stage4.process_window(
                        w_i, w_q, trig_srv.nco_step_u28, trig_srv.freq_norm_q1_31
                    )
                    if taps is not None:
                        taps.stage4_outputs.append(s4_out)
                    cand = self.stage5.decode_candidate(trig_srv, s4_out)
                    if cand is not None:
                        trig_ovf = (
                            self.stage3.stats.dropped_fifo_full > 0
                            or self.stage3.stats.dropped_stale > 0
                        )
                        frame = self.stage6a.serialize(cand, iq_ovf=False, trig_ovf=trig_ovf)
                        frames.append(frame)

        if taps is not None:
            taps.stage0_i = np.concatenate(tap_s0_i) if tap_s0_i else np.zeros(0, dtype=np.int64)
            taps.stage0_q = np.concatenate(tap_s0_q) if tap_s0_q else np.zeros(0, dtype=np.int64)
            taps.stage1_win_starts = (
                np.concatenate(tap_ws) if tap_ws else np.zeros(0, dtype=np.int64)
            )
            taps.stage1_mag_re = (
                np.concatenate(tap_mr, axis=0) if tap_mr else np.zeros((0, 1792), dtype=np.int64)
            )
            taps.stage1_mag_im = (
                np.concatenate(tap_mi, axis=0) if tap_mi else np.zeros((0, 1792), dtype=np.int64)
            )

        return PipelineResult(
            frames=frames,
            stats=self.stage3.stats,
            samples_processed=n_used,
            taps=taps,
        )

    def process_cf32(
        self,
        iq_cf32: NDArray[np.complexfloating],
        adc_bits: int = 12,
        align_msb: bool = True,
        capture_taps: bool = False,
    ) -> PipelineResult:
        """Quantize normalized CF32 IQ through ADC model and run Stages 0–6a."""
        q_i, q_q = quantize_adc(iq_cf32, adc_bits=adc_bits, align_msb=align_msb)
        return self.process_iq_q15(q_i, q_q, capture_taps=capture_taps)
