"""Host PC SigMF IQ replay streamer for bladeRF 1.0 x115 (USB 3.0 TX -> AdsbRxCore -> RX)."""

from __future__ import annotations

import json
import math
import threading
import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sw.golden_model.reference import compare_against_reference
from sw.golden_model.stage6a_framing import DecodedFrame
from sw.golden_model.synth import BurstSpec

from .device import (
    BANK_SHELL,
    BLADERF_CHANNEL_RX0,
    BLADERF_CHANNEL_TX0,
    BLADERF_FORMAT_SC16_Q11,
    BLADERF_RX_X1,
    BLADERF_TX_X1,
    RX_STREAM_TIMEOUT_MS,
    SHELL_REG_CNT_SIGMF_SAMPLES,
    AdsbBladeRfController,
    BladeRfError,
    IqTapMode,
)
from .protocol import FpgaIqBlockRecord, FpgaPacketRecord, FpgaStreamParser
from .rf_debug import SigMfIqWriter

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

    # Zero flush trailer (flushes Stage 1 FFT + Stage 3/4/5 decoder + fills final FX3/sync_tx DMA buffer)
    pad_align = math.lcm(FX3_SS_BLOCK_WORDS, chunk_samples)
    total_after = sent + flush_trailer_samples
    rem = total_after % pad_align
    pad_samples = flush_trailer_samples + ((pad_align - rem) if rem else 0)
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
    iq_blocks_received: int = 0
    iq_samples_received: int = 0
    sigmf_capture: dict[str, object] | None = None


def _finite_or_none(val: float, digits: int = 3) -> float | None:
    if math.isnan(val) or math.isinf(val):
        return None
    return round(float(val), digits)


def stream_sigmf_file(
    ctrl: AdsbBladeRfController,
    meta_path: Path,
    *,
    sigmf_lshift: int = 0,
    pace_div: int = 16,
    lo_offset_hz: float = 0.0,
    enable_dc_notch: bool = True,
    max_seconds: float | None = None,
    flush_trailer_samples: int = DEFAULT_FLUSH_TRAILER_SAMPLES,
    on_frame: Callable[[DecodedFrame], None] | None = None,
    verify_golden: bool = False,
    compare_jsonl: Path | None = None,
    rx_already_enabled: bool = False,
    stop_event: threading.Event | None = None,
    tap_mode: IqTapMode = IqTapMode.OFF,
    record_sigmf: Path | None = None,
) -> ReplayResult:
    """Stream a SigMF recording over USB 3.0 TX into AdsbRxCore and collect decoded frames."""
    info = load_sigmf_metadata(meta_path)
    max_samples = (
        int(round(max_seconds * info.sample_rate_hz)) if max_seconds is not None else None
    )

    rx_chunk_words = DEFAULT_CHUNK_SAMPLES if tap_mode == IqTapMode.CONTINUOUS else FX3_SS_BLOCK_WORDS
    backend = ctrl.backend
    if not rx_already_enabled:
        num_bufs = 32 if tap_mode == IqTapMode.CONTINUOUS else 16
        num_xfers = 16 if tap_mode == IqTapMode.CONTINUOUS else 4
        backend.sync_config(
            BLADERF_RX_X1,
            BLADERF_FORMAT_SC16_Q11,
            num_bufs,
            rx_chunk_words,
            num_xfers,
            RX_STREAM_TIMEOUT_MS,
        )
        backend.enable_module(BLADERF_CHANNEL_RX0, True)

    backend.sync_config(BLADERF_TX_X1, BLADERF_FORMAT_SC16_Q11, 32, DEFAULT_CHUNK_SAMPLES, 16, 5000)
    backend.enable_module(BLADERF_CHANNEL_TX0, True)

    # Configure Mode 2 AFTER enabling RX0/TX0 so FX3 streaming alt-setting sys_rst
    # does not reset adsb_csr_mailbox back to its default Mode 1 (ADSB_RF_LIVE).
    ctrl.configure_sigmf_mode(
        sigmf_lshift=sigmf_lshift,
        pace_div=pace_div,
        lo_offset_hz=lo_offset_hz,
        enable_dc_notch=enable_dc_notch,
    )
    if tap_mode != IqTapMode.OFF:
        ctrl.set_iq_tap_mode(tap_mode)
    sigmf_cnt_before = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_SIGMF_SAMPLES)

    parser = FpgaStreamParser(fs_hz=info.sample_rate_hz)
    frames: list[DecodedFrame] = []
    iq_writer = (
        SigMfIqWriter(
            record_sigmf,
            sample_rate_hz=info.sample_rate_hz,
            center_freq_hz=info.center_freq_hz or 1_090_000_000.0,
            extra_metadata={"adsb:source": "sigmf_hil_tap", "adsb:tap_mode": tap_mode.name},
        )
        if record_sigmf is not None
        else None
    )
    tx_done = threading.Event()
    tx_error: list[BaseException] = []
    samples_sent = 0

    def _rx_worker() -> None:
        quiet_polls = 0
        while True:
            try:
                raw = backend.sync_rx(rx_chunk_words, timeout_ms=400)
                recs = parser.feed(raw)
                got_data = False
                for rec in recs:
                    if isinstance(rec, FpgaPacketRecord):
                        got_data = True
                        frames.append(rec.frame)
                        if on_frame is not None:
                            on_frame(rec.frame)
                    elif isinstance(rec, FpgaIqBlockRecord):
                        got_data = True
                        if iq_writer is not None:
                            iq_writer.write_block(rec)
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
            if stop_event is not None and stop_event.is_set():
                break
            backend.sync_tx(chunk, timeout_ms=5000)
            samples_sent += len(chunk) // 4

        # Wait for in-flight USB/FX3 TX buffers to finish pacing through AdsbRxCore
        drain_deadline = time.monotonic() + 1.5
        last_delta = -1
        stall_polls = 0
        while time.monotonic() < drain_deadline:
            cur_cnt = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_SIGMF_SAMPLES)
            delta = (cur_cnt - sigmf_cnt_before) & 0xFFFFFFFF
            if delta >= samples_sent:
                break
            if delta == last_delta:
                stall_polls += 1
                if stall_polls >= 5:
                    break
            else:
                stall_polls = 0
                last_delta = delta
            time.sleep(0.01)

        ctrl.flush_dma_now()
        # On USB 2.0 HS the FPGA flushes 1024-word blocks while libbladeRF sync_rx
        # enforces 2048-word buffers; allow one heartbeat cycle to complete any odd HS block.
        if backend.device_info().get("usb_speed") == "HIGH_SPEED":
            time.sleep(0.30)
    except BaseException as exc:
        tx_error.append(exc)
    finally:
        tx_done.set()
        rx_thread.join(timeout=5.0)
        if tap_mode != IqTapMode.OFF:
            ctrl.set_iq_tap_mode(IqTapMode.OFF)
        backend.enable_module(BLADERF_CHANNEL_TX0, False)
        if not rx_already_enabled:
            backend.enable_module(BLADERF_CHANNEL_RX0, False)
        sigmf_summary = iq_writer.close() if iq_writer is not None else None

    if tx_error:
        raise tx_error[0]

    elapsed = time.monotonic() - t0
    golden_cmp: dict[str, object] | None = None
    if compare_jsonl is not None:
        golden_cmp = compare_frames_against_jsonl(
            hw_frames=frames,
            jsonl_path=compare_jsonl,
            max_seconds=max_seconds,
            fs_hz=info.sample_rate_hz,
        )
        if verify_golden:
            golden_cmp["python_golden"] = compare_frames_against_golden(
                meta_path=meta_path,
                hw_frames=frames,
                max_seconds=max_seconds,
                lo_offset_hz=lo_offset_hz,
                enable_dc_notch=enable_dc_notch,
            )
    elif verify_golden:
        golden_cmp = compare_frames_against_golden(
            meta_path=meta_path,
            hw_frames=frames,
            max_seconds=max_seconds,
            lo_offset_hz=lo_offset_hz,
            enable_dc_notch=enable_dc_notch,
        )

    return ReplayResult(
        samples_sent=samples_sent,
        frames=frames,
        heartbeats=parser.heartbeats_ok,
        crc_errors=parser.crc_errors,
        elapsed_s=elapsed,
        golden_comparison=golden_cmp,
        iq_blocks_received=parser.iq_blocks_ok,
        iq_samples_received=parser.iq_samples_ok,
        sigmf_capture=sigmf_summary,
    )


def load_reference_jsonl(
    jsonl_path: Path,
    *,
    max_seconds: float | None = None,
    fs_hz: float = 8_000_000.0,
) -> list[DecodedFrame]:
    """Load precomputed golden/reference JSONL frames (DecodedFrame.to_json_dict schema)."""
    jsonl_path = Path(jsonl_path)
    max_samples = (max_seconds * fs_hz) if max_seconds is not None else None
    frames: list[DecodedFrame] = []
    with jsonl_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            d = json.loads(line)
            fr = DecodedFrame(
                payload_112=int(d["payload"], 16),
                err_bits=int(d["err_bits"]),
                df=int(d["df"]),
                icao_hit=bool(d.get("icao_hit", False)),
                shift_ambig=bool(d.get("shift_ambig", False)),
                iq_ovf=bool(d.get("iq_ovf", False)),
                trig_ovf=bool(d.get("trig_ovf", False)),
                toa_samples_uq48_16=int(d["toa_uq48_16"]),
                freq_norm_q1_31=int(d["freq_q1_31"]),
                cn0_dbhz_q8_8=int(d["cn0_q8_8"]),
                seq_num=int(d.get("seq", 0)),
                fs_hz=fs_hz,
            )
            if max_samples is not None and fr.toa_samples >= max_samples:
                continue
            frames.append(fr)
    return frames


def compare_frames_against_jsonl(
    hw_frames: list[DecodedFrame],
    jsonl_path: Path,
    *,
    max_seconds: float | None = None,
    fs_hz: float = 8_000_000.0,
    toa_match_window_samples: float = 160.0,
) -> dict[str, object]:
    """Score hardware-decoded frames directly against a precomputed golden JSONL file."""
    ref_frames = load_reference_jsonl(jsonl_path, max_seconds=max_seconds, fs_hz=fs_hz)
    ref_cmp = compare_against_reference(
        hw_frames,
        ref_frames,
        fs_hz=fs_hz,
        toa_match_window_samples=toa_match_window_samples,
    )

    # Also compute RMS TOA/frequency deltas across matched pairs
    used_ref: set[int] = set()
    toa_diffs_ns: list[float] = []
    freq_diffs_hz: list[float] = []
    ns_per_sample = 1e9 / fs_hz
    for d in hw_frames:
        best_idx: int | None = None
        best_dt = toa_match_window_samples
        for idx, r in enumerate(ref_frames):
            if idx in used_ref:
                continue
            dt = abs(d.toa_samples - r.toa_samples)
            if dt <= best_dt and d.payload_112 == r.payload_112:
                best_dt = dt
                best_idx = idx
        if best_idx is None:
            continue
        used_ref.add(best_idx)
        r = ref_frames[best_idx]
        toa_diffs_ns.append((d.toa_samples - r.toa_samples) * ns_per_sample)
        freq_diffs_hz.append(d.freq_hz - r.freq_hz)

    toa_rms_ns = (
        float(np.sqrt(np.mean(np.square(toa_diffs_ns)))) if toa_diffs_ns else float("nan")
    )
    freq_rms_hz = (
        float(np.sqrt(np.mean(np.square(freq_diffs_hz)))) if freq_diffs_hz else float("nan")
    )

    hw_payloads = {f.payload_hex for f in hw_frames}
    ref_payloads = {f.payload_hex for f in ref_frames}
    inter_payloads = hw_payloads & ref_payloads
    recall = (len(inter_payloads) / len(ref_payloads)) if ref_payloads else 1.0
    precision = (len(inter_payloads) / len(hw_payloads)) if hw_payloads else 1.0

    matched = ref_cmp.common_frames
    frame_recall = (matched / len(ref_frames)) if ref_frames else 1.0
    frame_precision = (matched / len(hw_frames)) if hw_frames else 1.0

    return {
        "jsonl_path": str(jsonl_path),
        "hw_frame_count": len(hw_frames),
        "ref_frame_count": len(ref_frames),
        "matched": matched,
        "fpga_only": len(hw_frames) - matched,
        "ref_only": len(ref_frames) - matched,
        "hw_unique_payloads": len(hw_payloads),
        "ref_unique_payloads": len(ref_payloads),
        "matched_unique_payloads": len(inter_payloads),
        "recall": round(recall, 6),
        "precision": round(precision, 6),
        "frame_recall": round(frame_recall, 6),
        "frame_precision": round(frame_precision, 6),
        "toa_rms_ns": _finite_or_none(toa_rms_ns, 3),
        "toa_diff_p95_ns": _finite_or_none(ref_cmp.toa_diff_p95_ns, 3),
        "toa_diff_p99_ns": _finite_or_none(ref_cmp.toa_diff_p99_ns, 3),
        "freq_rms_hz": _finite_or_none(freq_rms_hz, 3),
        "freq_diff_p95_hz": _finite_or_none(ref_cmp.freq_diff_p95_hz, 3),
        "freq_diff_p99_hz": _finite_or_none(ref_cmp.freq_diff_p99_hz, 3),
        "cn0_bias_db": _finite_or_none(ref_cmp.cn0_diff_bias_db, 4),
        "cn0_diff_p95_db": _finite_or_none(ref_cmp.cn0_diff_p95_db, 4),
        "pass_98pct": recall >= 0.98,
        "pass_99_8pct": recall >= 0.998,
    }


def synthesize_selftest_sigmf(
    tmp_dir: Path,
) -> tuple[Path, list[BurstSpec], list[DecodedFrame]]:
    """Create a compact deterministic 3-burst DF17 ci16_le SigMF dataset for Mode 2 HIL selftest."""
    from sw.golden_model.config import ModelConfig, RuntimeCsr
    from sw.golden_model.fixed_point import quantize_adc
    from sw.golden_model.pipeline import AdsbRxGoldenModel
    from sw.golden_model.synth import (
        generate_awgn,
        make_valid_df17_payload,
        synthesize_modes_burst,
    )

    tmp_dir = Path(tmp_dir)
    tmp_dir.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(0x41445342)
    n_samples = 24_576  # 3.072 ms @ 8.000 Msps (multiple of 128)
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    burst_params = [
        (4096.25, 0.0, 0.3),
        (10240.50, 250_000.0, -1.1),
        (16384.75, -300_000.0, 2.2),
    ]
    specs: list[BurstSpec] = []
    for toa, freq_hz, phase_rad in burst_params:
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=toa,
            freq_hz=freq_hz,
            cn0_avg_dbhz=80.0,
            phase_rad=phase_rad,
        )
        specs.append(spec)
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)

    q_i, q_q = quantize_adc(iq, adc_bits=12, align_msb=True)
    interleaved = np.empty(2 * n_samples, dtype="<i2")
    interleaved[0::2] = q_i.astype("<i2")
    interleaved[1::2] = q_q.astype("<i2")

    data_path = tmp_dir / "selftest.sigmf-data"
    meta_path = tmp_dir / "selftest.sigmf-meta"
    interleaved.tofile(data_path)
    meta_path.write_text(
        json.dumps(
            {
                "global": {
                    "core:datatype": "ci16_le",
                    "core:sample_rate": 8_000_000,
                    "core:description": "Deterministic 3-burst DF17 selftest (0, +250k, -300k Hz)",
                },
                "captures": [{"core:sample_start": 0, "core:frequency": 1_090_000_000}],
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    cfg = ModelConfig(csr=RuntimeCsr(enable_dc_notch=False))
    gm_res = AdsbRxGoldenModel(cfg).process_iq_q15(q_i, q_q)
    return meta_path, specs, gm_res.frames


def compare_frames_against_golden(
    meta_path: Path,
    hw_frames: list[DecodedFrame],
    *,
    max_seconds: float | None = None,
    lo_offset_hz: float = 0.0,
    enable_dc_notch: bool = True,
) -> dict[str, object]:
    """Compare hardware bladeRF x115 decoded frames against sw/golden_model/."""
    from sw.golden_model.config import ModelConfig, RuntimeCsr
    from sw.golden_model.run_sigmf import run_sigmf_file

    cfg = ModelConfig(csr=RuntimeCsr(lo_offset_hz=lo_offset_hz, enable_dc_notch=enable_dc_notch))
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
