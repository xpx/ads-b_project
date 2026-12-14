"""Host PC SigMF IQ replay streamer for bladeRF 1.0 x115 (USB 3.0 TX -> AdsbRxCore -> RX)."""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.golden_model.stage6a_framing import DecodedFrame

from .device import (
    BLADERF_CHANNEL_RX0,
    BLADERF_CHANNEL_TX0,
    BLADERF_FORMAT_SC16_Q11,
    BLADERF_RX_X1,
    BLADERF_TX_X1,
    AdsbBladeRfController,
    BladeRfError,
)
from .protocol import FpgaPacketRecord, FpgaStreamParser

DEFAULT_FLUSH_TRAILER_SAMPLES = 20_000
DEFAULT_CHUNK_SAMPLES = 16_384
FX3_SS_BLOCK_WORDS = 2048


@dataclass(frozen=True)
class SigMfMetadata:
    meta_path: Path
    data_path: Path
    datatype: str
    sample_rate_hz: float
    total_samples: int
    center_freq_hz: float | None = None


def load_sigmf_metadata(meta_path: Path) -> SigMfMetadata:
    """Parse a .sigmf-meta file and locate its sibling .sigmf-data file."""
    meta_path = Path(meta_path)
    raw = json.loads(meta_path.read_text(encoding="utf-8"))
    g = raw.get("global", {})
    datatype = str(g.get("core:datatype", "")).lower()
    sample_rate = float(g.get("core:sample_rate", 0.0))
    if datatype not in ("ci16_le", "cf32_le"):
        raise ValueError(f"Unsupported SigMF datatype {datatype!r}; expected ci16_le or cf32_le")
    if abs(sample_rate - 8_000_000.0) > 1.0:
        raise ValueError(
            f"SigMF sample_rate must be 8,000,000 Hz for AdsbRxCore, got {sample_rate}"
        )

    data_path = meta_path.with_suffix(".sigmf-data")
    if not data_path.is_file():
        raise FileNotFoundError(f"Missing sibling SigMF data file: {data_path}")

    bytes_per_sample = 4 if datatype == "ci16_le" else 8
    total_samples = data_path.stat().st_size // bytes_per_sample

    center_freq = None
    captures = raw.get("captures", [])
    if captures and "core:frequency" in captures[0]:
        center_freq = float(captures[0]["core:frequency"])

    return SigMfMetadata(
        meta_path=meta_path,
        data_path=data_path,
        datatype=datatype,
        sample_rate_hz=sample_rate,
        total_samples=total_samples,
        center_freq_hz=center_freq,
    )


def iter_sigmf_ci16_chunks(
    info: SigMfMetadata,
    *,
    chunk_samples: int = DEFAULT_CHUNK_SAMPLES,
    max_samples: int | None = None,
    flush_trailer_samples: int = DEFAULT_FLUSH_TRAILER_SAMPLES,
    cf32_scale: float = 32767.0,
) -> Iterator[bytes]:
    """Yield 32-bit ci16_le sample byte chunks (padded to multiples of 2048 words) + zero trailer."""
    target = info.total_samples if max_samples is None else min(info.total_samples, max_samples)
    sent = 0

    if info.datatype == "ci16_le":
        with info.data_path.open("rb") as f:
            while sent < target:
                take = min(chunk_samples, target - sent)
                chunk = f.read(take * 4)
                if not chunk:
                    break
                sent += len(chunk) // 4
                yield chunk
    else:
        mm = np.memmap(info.data_path, dtype="<f4", mode="r", shape=(info.total_samples, 2))
        while sent < target:
            take = min(chunk_samples, target - sent)
            blk = np.asarray(mm[sent : sent + take], dtype=np.float32)
            scaled = np.clip(np.rint(blk * cf32_scale), -32767.0, 32767.0).astype("<i2")
            sent += take
            yield scaled.tobytes()

    # Zero flush trailer (flushes Stage 1 FFT + Stage 3/4/5 decoder + pads to FX3 DMA block)
    total_after = sent + flush_trailer_samples
    rem = total_after % FX3_SS_BLOCK_WORDS
    pad_samples = flush_trailer_samples + ((FX3_SS_BLOCK_WORDS - rem) if rem else 0)
    zero_blk = bytes(chunk_samples * 4)
    left = pad_samples
    while left > 0:
        n = min(left, chunk_samples)
        yield zero_blk[: n * 4]
        left -= n


@dataclass
class ReplayResult:
    samples_sent: int
    frames: list[DecodedFrame]
    heartbeats: int
    crc_errors: int
    elapsed_s: float
    golden_comparison: dict[str, object] | None = None


def stream_sigmf_file(
    ctrl: AdsbBladeRfController,
    meta_path: Path,
    *,
    sigmf_lshift: int = 0,
    pace_div: int = 16,
    lo_offset_hz: float = 0.0,
    max_seconds: float | None = None,
    flush_trailer_samples: int = DEFAULT_FLUSH_TRAILER_SAMPLES,
    on_frame: Callable[[DecodedFrame], None] | None = None,
    verify_golden: bool = False,
    rx_already_enabled: bool = False,
) -> ReplayResult:
    """Stream a SigMF recording over USB 3.0 TX into AdsbRxCore and collect decoded frames."""
    info = load_sigmf_metadata(meta_path)
    max_samples = (
        int(round(max_seconds * info.sample_rate_hz)) if max_seconds is not None else None
    )

    ctrl.configure_sigmf_mode(
        sigmf_lshift=sigmf_lshift,
        pace_div=pace_div,
        lo_offset_hz=lo_offset_hz,
    )

    backend = ctrl.backend
    if not rx_already_enabled:
        backend.sync_config(BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11, 32, FX3_SS_BLOCK_WORDS, 16, 1000)
        backend.enable_module(BLADERF_CHANNEL_RX0, True)

    backend.sync_config(BLADERF_TX_X1, BLADERF_FORMAT_SC16_Q11, 32, DEFAULT_CHUNK_SAMPLES, 16, 5000)
    backend.enable_module(BLADERF_CHANNEL_TX0, True)

    parser = FpgaStreamParser(fs_hz=info.sample_rate_hz)
    frames: list[DecodedFrame] = []
    tx_done = threading.Event()
    tx_error: list[BaseException] = []
    samples_sent = 0

    def _rx_worker() -> None:
        quiet_polls = 0
        while True:
            try:
                raw = backend.sync_rx(FX3_SS_BLOCK_WORDS, timeout_ms=250)
                recs = parser.feed(raw)
                got_data = False
                for rec in recs:
                    if isinstance(rec, FpgaPacketRecord):
                        got_data = True
                        frames.append(rec.frame)
                        if on_frame is not None:
                            on_frame(rec.frame)
                if tx_done.is_set():
                    if got_data:
                        quiet_polls = 0
                    else:
                        quiet_polls += 1
                        if quiet_polls >= 3:
                            break
            except BladeRfError:
                if tx_done.is_set():
                    quiet_polls += 1
                    if quiet_polls >= 2:
                        break

    rx_thread = threading.Thread(target=_rx_worker, name="sigmf-rx-collector", daemon=True)
    t0 = time.monotonic()
    rx_thread.start()

    try:
        for chunk in iter_sigmf_ci16_chunks(
            info,
            chunk_samples=DEFAULT_CHUNK_SAMPLES,
            max_samples=max_samples,
            flush_trailer_samples=flush_trailer_samples,
        ):
            backend.sync_tx(chunk, timeout_ms=5000)
            samples_sent += len(chunk) // 4
        ctrl.flush_dma_now()
    except BaseException as exc:
        tx_error.append(exc)
    finally:
        tx_done.set()
        rx_thread.join(timeout=5.0)
        backend.enable_module(BLADERF_CHANNEL_TX0, False)
        if not rx_already_enabled:
            backend.enable_module(BLADERF_CHANNEL_RX0, False)

    if tx_error:
        raise tx_error[0]

    elapsed = time.monotonic() - t0
    golden_cmp: dict[str, object] | None = None
    if verify_golden:
        golden_cmp = compare_frames_against_golden(
            meta_path=meta_path,
            hw_frames=frames,
            max_seconds=max_seconds,
            lo_offset_hz=lo_offset_hz,
        )

    return ReplayResult(
        samples_sent=samples_sent,
        frames=frames,
        heartbeats=parser.heartbeats_ok,
        crc_errors=parser.crc_errors,
        elapsed_s=elapsed,
        golden_comparison=golden_cmp,
    )


def compare_frames_against_golden(
    meta_path: Path,
    hw_frames: list[DecodedFrame],
    *,
    max_seconds: float | None = None,
    lo_offset_hz: float = 0.0,
) -> dict[str, object]:
    """Compare hardware bladeRF x115 decoded frames against sim/golden_model/."""
    from sim.golden_model.config import ModelConfig, RuntimeCsr
    from sim.golden_model.run_sigmf import run_sigmf_file

    cfg = ModelConfig(csr=RuntimeCsr(lo_offset_hz=lo_offset_hz))
    golden_frames, _stats = run_sigmf_file(meta_path, cfg=cfg, max_seconds=max_seconds)

    hw_payloads = {f.payload_hex for f in hw_frames}
    gold_payloads = {f.payload_hex for f in golden_frames}
    inter = hw_payloads & gold_payloads
    recall = (len(inter) / len(gold_payloads)) if gold_payloads else 1.0
    precision = (len(inter) / len(hw_payloads)) if hw_payloads else 1.0

    return {
        "hw_frame_count": len(hw_frames),
        "golden_frame_count": len(golden_frames),
        "hw_unique_payloads": len(hw_payloads),
        "golden_unique_payloads": len(gold_payloads),
        "matched_unique_payloads": len(inter),
        "recall": recall,
        "precision": precision,
        "pass_99_8pct": recall >= 0.998,
    }
