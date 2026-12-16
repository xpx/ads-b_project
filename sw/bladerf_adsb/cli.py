"""Unified CLI & persistent runtime daemon for bladeRF 1.0 x115 ADS-B Receiver."""

from __future__ import annotations

import argparse
import contextlib
import csv
import json
import signal
import socket
import sys
import tempfile
import threading
import time
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from sw.golden_model.stage6a_framing import DecodedFrame

from .device import (
    BANK_CORE,
    BANK_SHELL,
    BLADERF_CHANNEL_RX0,
    BLADERF_FORMAT_SC16_Q11,
    BLADERF_RX_X1,
    CORE_REG_CNT_FRAME_DROP,
    CORE_REG_LO_OFFSET_Q1_31,
    IQ_TAP_MODE_NAMES,
    LO_PROFILES,
    RX_STREAM_TIMEOUT_MS,
    SHELL_REG_CNT_IQ_BLK_SENT,
    SHELL_REG_CNT_IQ_DROP,
    SHELL_REG_CNT_PKT_DROP,
    SHELL_REG_CNT_SIGMF_SAMPLES,
    SHELL_REG_HB_PERIOD,
    AdsbBladeRfController,
    BladeRfBackend,
    BladeRfError,
    CtypesBladeRfBackend,
    IqTapMode,
    RxMode,
)
from .protocol import (
    AvrTcpServer,
    BeastTcpClient,
    BeastTcpServer,
    FpgaHeartbeatRecord,
    FpgaIqBlockRecord,
    FpgaPacketRecord,
    FpgaStreamParser,
    parse_host_port,
)
from .rf_debug import (
    SigMfIqWriter,
    analyze_iq_samples,
    load_ci16_iq,
    run_reference_comparison,
    save_rf_diagnostic_plot,
)
from .sigmf_streamer import (
    DEFAULT_CHUNK_SAMPLES,
    FX3_SS_BLOCK_WORDS,
    stream_sigmf_file,
    synthesize_selftest_sigmf,
)

CSV_COLUMNS: tuple[str, ...] = (
    "utc_iso",
    "unix_s",
    "seq",
    "df",
    "icao",
    "err_bits",
    "icao_hit",
    "shift_ambig",
    "iq_ovf",
    "trig_ovf",
    "cn0_dbhz",
    "freq_hz",
    "toa_s",
    "toa_samples",
    "payload",
)


class FrameSinkMux:
    """Routes decoded frames to console, optional JSONL/CSV, Beast TCP server/client, and AVR TCP."""

    def __init__(
        self,
        *,
        jsonl_path: Path | None = None,
        csv_path: Path | None = None,
        beast_listen: str | None = None,
        beast_connect: str | None = None,
        avr_listen: str | None = None,
        quiet: bool = False,
    ) -> None:
        self.quiet = quiet
        if jsonl_path is not None:
            jsonl_path.parent.mkdir(parents=True, exist_ok=True)
        self._jsonl_file = jsonl_path.open("a", encoding="utf-8") if jsonl_path else None
        self._csv_file = None
        self._csv_writer: csv.writer | None = None
        if csv_path is not None:
            csv_path.parent.mkdir(parents=True, exist_ok=True)
            write_header = not csv_path.exists() or csv_path.stat().st_size == 0
            self._csv_file = csv_path.open("a", encoding="utf-8", newline="")
            self._csv_writer = csv.writer(self._csv_file)
            if write_header:
                self._csv_writer.writerow(CSV_COLUMNS)
                self._csv_file.flush()
        self.beast_server: BeastTcpServer | None = None
        self.beast_client: BeastTcpClient | None = None
        self.avr_server: AvrTcpServer | None = None
        self.frame_count = 0

        if beast_listen:
            h, p = parse_host_port(beast_listen)
            self.beast_server = BeastTcpServer(h, p)
            self.beast_server.start()
        if beast_connect:
            h, p = parse_host_port(beast_connect, default_host="127.0.0.1")
            self.beast_client = BeastTcpClient(h, p)
        if avr_listen:
            h, p = parse_host_port(avr_listen)
            self.avr_server = AvrTcpServer(h, p)
            self.avr_server.start()

    def emit(self, frame: DecodedFrame) -> None:
        self.frame_count += 1
        if not self.quiet:
            print(
                f"#{self.frame_count:05d} DF{frame.df:02d} ICAO={frame.icao_hex} "
                f"err={frame.err_bits} C/N0={frame.cn0_dbhz:5.1f} dB-Hz "
                f"df={frame.freq_hz:+8.1f} Hz TOA={frame.toa_seconds:10.6f}s "
                f"{frame.payload_hex}",
                flush=True,
            )
        if self._jsonl_file is not None:
            self._jsonl_file.write(json.dumps(frame.to_json_dict()) + "\n")
            self._jsonl_file.flush()
        if self._csv_writer is not None and self._csv_file is not None:
            now_s = time.time()
            utc_iso = datetime.fromtimestamp(now_s, tz=UTC).isoformat(timespec="milliseconds")
            self._csv_writer.writerow(
                [
                    utc_iso,
                    f"{now_s:.6f}",
                    frame.seq_num,
                    frame.df,
                    frame.icao_hex,
                    frame.err_bits,
                    int(frame.icao_hit),
                    int(frame.shift_ambig),
                    int(frame.iq_ovf),
                    int(frame.trig_ovf),
                    f"{frame.cn0_dbhz:.4f}",
                    f"{frame.freq_hz:.3f}",
                    f"{frame.toa_seconds:.9f}",
                    f"{frame.toa_samples:.4f}",
                    frame.payload_hex,
                ]
            )
            self._csv_file.flush()
        if self.beast_server is not None:
            self.beast_server.send_frame(frame)
        if self.beast_client is not None:
            self.beast_client.send_frame(frame)
        if self.avr_server is not None:
            self.avr_server.send_frame(frame)

    def close(self) -> None:
        if self.beast_server is not None:
            self.beast_server.stop()
        if self.beast_client is not None:
            self.beast_client.close()
        if self.avr_server is not None:
            self.avr_server.stop()
        if self._jsonl_file is not None:
            self._jsonl_file.close()
        if self._csv_file is not None:
            self._csv_file.close()


class PersistentReceiverDaemon:
    """Owns the single libbladeRF USB handle while serving Beast/AVR + live JSON control socket."""

    def __init__(
        self,
        ctrl: AdsbBladeRfController,
        sinks: FrameSinkMux,
        ctrl_listen: str = "127.0.0.1:30099",
        on_rx_enabled: Callable[[], None] | None = None,
        iq_writer: SigMfIqWriter | None = None,
        rx_chunk_words: int = FX3_SS_BLOCK_WORDS,
        rx_recover_after_errors: int = 8,
    ) -> None:
        self.ctrl = ctrl
        self.sinks = sinks
        self.ctrl_host, self.ctrl_port = parse_host_port(ctrl_listen, default_host="127.0.0.1")
        self._reapply_mode = on_rx_enabled
        self._iq_writer = iq_writer
        self._rx_chunk_words = rx_chunk_words
        self._rx_recover_after_errors = max(1, int(rx_recover_after_errors))
        self._rx_recoveries = 0
        self._rx_consecutive_errors = 0
        self._last_rx_error: str | None = None
        self._usb_lock = threading.Lock()
        self._stop = threading.Event()
        self._ctrl_sock: socket.socket | None = None
        self._parser = FpgaStreamParser()
        self._active_sigmf: threading.Thread | None = None

    @property
    def bound_ctrl_port(self) -> int:
        if self._ctrl_sock is None:
            return self.ctrl_port
        return int(self._ctrl_sock.getsockname()[1])

    def _configure_and_enable_rx(self, *, disable_first: bool = False) -> None:
        """Configure libbladeRF sync RX with safe heartbeat timeout and re-apply FPGA mode."""
        backend = self.ctrl.backend
        num_bufs = 32 if self._rx_chunk_words > FX3_SS_BLOCK_WORDS else 16
        num_xfers = 16 if self._rx_chunk_words > FX3_SS_BLOCK_WORDS else 4
        if disable_first:
            with contextlib.suppress(BladeRfError):
                backend.enable_module(BLADERF_CHANNEL_RX0, False)
        backend.sync_config(
            BLADERF_RX_X1,
            BLADERF_FORMAT_SC16_Q11,
            num_bufs,
            self._rx_chunk_words,
            num_xfers,
            RX_STREAM_TIMEOUT_MS,
        )
        backend.enable_module(BLADERF_CHANNEL_RX0, True)
        self._parser.reset_buffer()
        if self._reapply_mode is not None:
            self._reapply_mode()

    def _recover_rx_stream(self, err: BladeRfError) -> None:
        """Restart a stalled/dead libbladeRF async RX stream and restore FPGA RF/mode CSRs."""
        ts = datetime.now(UTC).isoformat(timespec="seconds")
        print(
            f"[{ts}] [adsb-bladerf] RX stream stalled after {self._rx_consecutive_errors} "
            f"consecutive error(s) ({err}); restarting RX0...",
            file=sys.stderr,
            flush=True,
        )
        try:
            self._configure_and_enable_rx(disable_first=True)
            self._rx_recoveries += 1
            self._rx_consecutive_errors = 0
            print(
                f"[{ts}] [adsb-bladerf] RX0 stream recovered (total recoveries: {self._rx_recoveries}).",
                file=sys.stderr,
                flush=True,
            )
        except BladeRfError as rec_exc:
            self._last_rx_error = str(rec_exc)
            print(
                f"[{ts}] [adsb-bladerf] RX0 recovery failed ({rec_exc}); will retry.",
                file=sys.stderr,
                flush=True,
            )
            time.sleep(0.25)

    def handle_control_command(self, req: dict[str, Any]) -> dict[str, Any]:
        cmd = str(req.get("cmd", "")).lower()
        with self._usb_lock:
            if cmd == "status":
                st = self.ctrl.dump_status()
                st["host_frames"] = self.sinks.frame_count
                st["parser_crc_errors"] = self._parser.crc_errors
                st["parser_heartbeats"] = self._parser.heartbeats_ok
                st["parser_iq_blocks"] = self._parser.iq_blocks_ok
                st["parser_iq_samples"] = self._parser.iq_samples_ok
                st["rx_stream_recoveries"] = self._rx_recoveries
                st["rx_consecutive_errors"] = self._rx_consecutive_errors
                st["last_rx_error"] = self._last_rx_error
                return {"ok": True, "status": st}
            if cmd == "rf":
                prof_name = str(req.get("lo_profile", "+500k"))
                gain_db = int(req.get("gain", 40))
                rf_lshift = int(req.get("rf_lshift", 4))
                prof = self.ctrl.configure_rf_profile(
                    profile_name=prof_name,
                    gain_db=gain_db,
                    rf_lshift=rf_lshift,
                )
                self._reapply_mode = lambda p=prof_name, g=gain_db, s=rf_lshift: (
                    self.ctrl.configure_rf_profile(profile_name=p, gain_db=g, rf_lshift=s)
                )
                return {"ok": True, "mode": "rf", "lo_profile": prof.name}
            if cmd == "snapshot":
                out_prefix = Path(req["out"])
                plot_path = Path(req["plot"]) if req.get("plot") else None
                run_ref = bool(req.get("run_ref", False))
                timeout_s = float(req.get("timeout", 3.0))
                prev_st = self.ctrl.dump_status()
                prev_tap = IqTapMode[str(prev_st.get("iq_tap_mode", "OFF"))]
                snap_writer = SigMfIqWriter(
                    out_prefix,
                    extra_metadata={"adsb:source": "ctl_snapshot", "adsb:tap_mode": "SNAPSHOT"},
                )
                snap_frames: list[DecodedFrame] = []
                try:
                    self.ctrl.set_iq_tap_mode(IqTapMode.SNAPSHOT)
                    time.sleep(0.015)  # Allow 8,192-sample ring (1.024 ms) to fill cleanly
                    self.ctrl.trigger_iq_snapshot()
                    self.ctrl.flush_dma_now()
                    deadline = time.monotonic() + timeout_s
                    while time.monotonic() < deadline and snap_writer.total_samples < 8192:
                        try:
                            raw = self.ctrl.backend.sync_rx(self._rx_chunk_words, timeout_ms=250)
                        except BladeRfError:
                            if snap_writer.total_samples > 0:
                                self.ctrl.flush_dma_now()
                            continue
                        for rec in self._parser.feed(raw):
                            if isinstance(rec, FpgaPacketRecord):
                                snap_frames.append(rec.frame)
                                self.sinks.emit(rec.frame)
                            elif isinstance(rec, FpgaIqBlockRecord):
                                snap_writer.write_block(rec)
                                if rec.num_samples < 507:
                                    deadline = 0.0
                finally:
                    self.ctrl.set_iq_tap_mode(prev_tap)
                    sigmf_info = snap_writer.close()

                iq = load_ci16_iq(Path(sigmf_info["data_path"]))
                rf_stats = analyze_iq_samples(iq, fs_hz=8_000_000.0)
                plot_saved: str | None = None
                if plot_path is not None and len(iq) > 0:
                    save_rf_diagnostic_plot(
                        iq,
                        8_000_000.0,
                        plot_path,
                        rf_stats,
                        fpga_frames=snap_frames,
                        first_sample_cnt=int(sigmf_info["first_sample_cnt"] or 0),
                    )
                    plot_saved = str(plot_path)
                ref_cmp = None
                if run_ref and len(iq) >= 1200:
                    ref_cmp = run_reference_comparison(
                        Path(sigmf_info["meta_path"]),
                        snap_frames,
                        first_sample_cnt=int(sigmf_info["first_sample_cnt"] or 0),
                    )
                return {
                    "ok": True,
                    "mode": "snapshot",
                    "sigmf": sigmf_info,
                    "rf_stats": rf_stats,
                    "plot": plot_saved,
                    "reference": ref_cmp,
                }
            if cmd == "raw":
                self.ctrl.set_mode(RxMode.RAW_IQ_PASSTHROUGH, force_reset=True)
                self._reapply_mode = lambda: self.ctrl.set_mode(
                    RxMode.RAW_IQ_PASSTHROUGH, force_reset=True
                )
                return {"ok": True, "mode": "raw"}
            if cmd == "csr_read":
                val = self.ctrl.csr_read(int(req["bank"]), int(req["addr"]))
                return {"ok": True, "value": val, "hex": f"0x{val:08x}"}
            if cmd == "csr_write":
                self.ctrl.csr_write(int(req["bank"]), int(req["addr"]), int(req["value"]))
                return {"ok": True}
            if cmd == "sigmf":
                meta = Path(req["meta"])
                cmp_jsonl = Path(req["compare_jsonl"]) if req.get("compare_jsonl") else None
                res = stream_sigmf_file(
                    self.ctrl,
                    meta,
                    sigmf_lshift=int(req.get("sigmf_lshift", 0)),
                    pace_div=int(req.get("pace_div", 16)),
                    lo_offset_hz=float(req.get("lo_offset_hz", 0.0)),
                    enable_dc_notch=not bool(req.get("disable_dc_notch", False)),
                    max_seconds=req.get("max_seconds"),
                    on_frame=self.sinks.emit,
                    verify_golden=bool(req.get("verify_golden", False)),
                    compare_jsonl=cmp_jsonl,
                    rx_already_enabled=True,
                )
                return {
                    "ok": True,
                    "mode": "sigmf",
                    "samples_sent": res.samples_sent,
                    "frames_decoded": len(res.frames),
                    "crc_errors": res.crc_errors,
                    "elapsed_s": round(res.elapsed_s, 3),
                    "golden": res.golden_comparison,
                }
            if cmd == "stop":
                self._stop.set()
                return {"ok": True, "stopping": True}
            return {"ok": False, "error": f"Unknown control command: {cmd!r}"}

    def _ctrl_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.ctrl_host, self.ctrl_port))
        srv.listen(8)
        srv.settimeout(0.25)
        self._ctrl_sock = srv
        while not self._stop.is_set():
            try:
                conn, _addr = srv.accept()
            except TimeoutError:
                continue
            except OSError:
                break
            with conn:
                conn.settimeout(30.0)
                try:
                    data = b""
                    while not data.endswith(b"\n"):
                        chunk = conn.recv(4096)
                        if not chunk:
                            break
                        data += chunk
                    req = json.loads(data.decode("utf-8"))
                    resp = self.handle_control_command(req)
                except Exception as exc:
                    resp = {"ok": False, "error": str(exc)}
                conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
        srv.close()

    def run_forever(self) -> None:
        ctrl_thread = threading.Thread(target=self._ctrl_loop, name="adsb-ctrl-sock", daemon=True)
        ctrl_thread.start()

        backend = self.ctrl.backend
        with self._usb_lock:
            self._configure_and_enable_rx(disable_first=False)

        try:
            while not self._stop.is_set():
                # Acquire lock briefly for each RX poll so control commands cleanly interleave
                if not self._usb_lock.acquire(timeout=0.1):
                    continue
                try:
                    raw = backend.sync_rx(self._rx_chunk_words, timeout_ms=250)
                    self._rx_consecutive_errors = 0
                    for rec in self._parser.feed(raw):
                        if isinstance(rec, FpgaPacketRecord):
                            self.sinks.emit(rec.frame)
                        elif (
                            isinstance(rec, FpgaIqBlockRecord)
                            and self._iq_writer is not None
                            and not self._iq_writer.write_block(rec)
                        ):
                            self.ctrl.set_iq_tap_mode(IqTapMode.OFF)
                            self._iq_writer = None
                except BladeRfError as exc:
                    self._last_rx_error = str(exc)
                    self._rx_consecutive_errors += 1
                    if self._rx_consecutive_errors >= self._rx_recover_after_errors:
                        self._recover_rx_stream(exc)
                finally:
                    self._usb_lock.release()
        finally:
            self._stop.set()
            backend.enable_module(BLADERF_CHANNEL_RX0, False)
            if self._iq_writer is not None:
                self._iq_writer.close()
            ctrl_thread.join(timeout=1.0)


def send_control_command(ctrl_addr: str, payload: dict[str, Any]) -> dict[str, Any]:
    host, port = parse_host_port(ctrl_addr, default_host="127.0.0.1")
    with socket.create_connection((host, port), timeout=60.0) as sock:
        sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        buf = b""
        while not buf.endswith(b"\n"):
            chunk = sock.recv(4096)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf.decode("utf-8"))


def _open_controller(device_spec: str | None) -> tuple[BladeRfBackend, AdsbBladeRfController]:
    backend = CtypesBladeRfBackend()
    backend.open(device_spec)
    return backend, AdsbBladeRfController(backend)


def _ensure_fpga_or_log(
    ctrl: AdsbBladeRfController,
    *,
    bitstream: Path | None = None,
    auto_load: bool = True,
    force_reload: bool = False,
) -> dict[str, Any]:
    info = ctrl.ensure_fpga_loaded(
        bitstream=bitstream,
        auto_load=auto_load,
        force_reload=force_reload,
    )
    if info["loaded"]:
        print(
            f"Loaded bladeRF FPGA bitstream: {info['bitstream']} "
            f"(SHELL_ID={info['shell_id']}, CORE_BUILD_ID={info['core_build_id']}, "
            f"pll_locked={info['pll_locked']})",
            file=sys.stderr,
            flush=True,
        )
    return info


def _add_bitstream_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--bitstream",
        type=Path,
        default=None,
        help="Optional .rbf/.rbf.gz bitstream path override (defaults to local build or bundled image)",
    )
    parser.add_argument(
        "--reload-fpga",
        action="store_true",
        help="Force loading the FPGA bitstream even if the ADS-B image is already programmed",
    )
    parser.add_argument(
        "--no-auto-load",
        action="store_true",
        help="Disable automatic FPGA bitstream loading when unconfigured or mismatched",
    )


def run_hardware_selftest(
    ctrl: AdsbBladeRfController,
    *,
    bitstream: Path | None = None,
    skip_rf: bool = False,
    auto_load: bool = True,
    force_reload: bool = False,
) -> dict[str, Any]:
    """Run a deterministic 5-stage hardware bring-up check on bladeRF 1.0 x115."""
    stages: dict[str, dict[str, Any]] = {}
    all_passed = True

    # Stage 1: Optional/auto FPGA bitstream load + SHELL_ID / CORE_BUILD_ID / PLL lock
    try:
        fpga_info = ctrl.ensure_fpga_loaded(
            bitstream=bitstream,
            auto_load=auto_load,
            force_reload=force_reload or (bitstream is not None),
        )
        ok = bool(fpga_info["pll_locked"])
        stages["fpga_ids"] = {
            "passed": ok,
            "loaded_bitstream": fpga_info["bitstream"],
            **{k: v for k, v in fpga_info.items() if k not in ("loaded", "bitstream")},
        }
    except Exception as exc:
        ok = False
        stages["fpga_ids"] = {"passed": False, "error": str(exc)}
    all_passed = all_passed and ok

    # Stage 2: CSR R/W loopback across both Bank 0x01 (Shell) and Bank 0x00 (Core AXI4-Lite)
    try:
        patterns = (0xA5A55A5A, 0x5A5AA5A5)
        checks: list[dict[str, Any]] = []
        ok = True
        for name, bank, addr in (
            ("shell_hb_period", BANK_SHELL, SHELL_REG_HB_PERIOD),
            ("core_lo_offset_q1_31", BANK_CORE, CORE_REG_LO_OFFSET_Q1_31),
        ):
            orig = ctrl.csr_read(bank, addr)
            try:
                for pat in patterns:
                    ctrl.csr_write(bank, addr, pat)
                    rd = ctrl.csr_read(bank, addr)
                    matched = rd == pat
                    checks.append(
                        {
                            "reg": name,
                            "wrote": f"0x{pat:08x}",
                            "read": f"0x{rd:08x}",
                            "matched": matched,
                        }
                    )
                    if not matched:
                        ok = False
            finally:
                ctrl.csr_write(bank, addr, orig)
        stages["csr_loopback"] = {"passed": ok, "checks": checks}
    except Exception as exc:
        ok = False
        stages["csr_loopback"] = {"passed": False, "error": str(exc)}
    all_passed = all_passed and ok

    # Stage 3: Mode 2 Synthetic 3-burst DF17 HIL (0 Hz, +250 kHz, -300 kHz) @ 8.000 Msps
    try:
        with tempfile.TemporaryDirectory(prefix="adsb_selftest_") as tmp:
            meta_path, _specs, golden_frames = synthesize_selftest_sigmf(Path(tmp))
            pre_sigmf = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_SIGMF_SAMPLES)
            pre_pdrop = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_PKT_DROP)

            res = stream_sigmf_file(
                ctrl,
                meta_path,
                sigmf_lshift=0,
                pace_div=16,
                lo_offset_hz=0.0,
                enable_dc_notch=False,
            )

            post_sigmf = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_SIGMF_SAMPLES)
            post_pdrop = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_PKT_DROP)
            core_fdrop = ctrl.csr_read(BANK_CORE, CORE_REG_CNT_FRAME_DROP)
            sigmf_delta = (post_sigmf - pre_sigmf) & 0xFFFFFFFF
            pdrop_delta = (post_pdrop - pre_pdrop) & 0xFFFFFFFF

            hw_by_pay = {f.payload_112: f for f in res.frames}
            matched_cnt = 0
            max_freq_err_hz = 0.0
            max_toa_err_ns = 0.0
            burst_details: list[dict[str, Any]] = []
            for gf in golden_frames:
                hf = hw_by_pay.get(gf.payload_112)
                if hf is not None:
                    matched_cnt += 1
                    ferr = abs(hf.freq_hz - gf.freq_hz)
                    terr = abs(hf.toa_samples - gf.toa_samples) * 125.0
                    max_freq_err_hz = max(max_freq_err_hz, ferr)
                    max_toa_err_ns = max(max_toa_err_ns, terr)
                    burst_details.append(
                        {
                            "payload": gf.payload_hex,
                            "matched": True,
                            "hw_freq_hz": round(hf.freq_hz, 2),
                            "gold_freq_hz": round(gf.freq_hz, 2),
                            "freq_err_hz": round(ferr, 2),
                            "toa_err_ns": round(terr, 2),
                            "hw_cn0_dbhz": round(hf.cn0_dbhz, 2),
                        }
                    )
                else:
                    burst_details.append({"payload": gf.payload_hex, "matched": False})

            ok = (
                len(golden_frames) == 3
                and matched_cnt == len(golden_frames)
                and res.crc_errors == 0
                and pdrop_delta == 0
                and core_fdrop == 0
                and sigmf_delta == res.samples_sent
                and max_freq_err_hz < 500.0
                and max_toa_err_ns < 100.0
            )
            stages["sigmf_hil"] = {
                "passed": ok,
                "samples_sent": res.samples_sent,
                "fpga_sigmf_samples_delta": sigmf_delta,
                "frames_decoded": len(res.frames),
                "expected_frames": len(golden_frames),
                "matched_frames": matched_cnt,
                "crc_errors": res.crc_errors,
                "pkt_drop_delta": pdrop_delta,
                "core_frame_drop": core_fdrop,
                "max_freq_err_hz": round(max_freq_err_hz, 2),
                "max_toa_err_ns": round(max_toa_err_ns, 2),
                "elapsed_s": round(res.elapsed_s, 3),
                "bursts": burst_details,
            }
    except Exception as exc:
        ok = False
        stages["sigmf_hil"] = {"passed": False, "error": str(exc)}
    all_passed = all_passed and ok

    # Stage 4: Mode 0 Raw IQ Passthrough (verify 1 full 2048-word FX3 DMA block without stall)
    try:
        ctrl.backend.set_sample_rate(BLADERF_CHANNEL_RX0, 8_000_000)
        ctrl.backend.sync_config(
            BLADERF_RX_X1,
            BLADERF_FORMAT_SC16_Q11,
            16,
            FX3_SS_BLOCK_WORDS,
            4,
            RX_STREAM_TIMEOUT_MS,
        )
        ctrl.backend.enable_module(BLADERF_CHANNEL_RX0, True)
        try:
            ctrl.set_mode(RxMode.RAW_IQ_PASSTHROUGH, force_reset=True)
            raw_blk = ctrl.backend.sync_rx(FX3_SS_BLOCK_WORDS, timeout_ms=1000)
        finally:
            ctrl.backend.enable_module(BLADERF_CHANNEL_RX0, False)
        expected_bytes = FX3_SS_BLOCK_WORDS * 4
        ok = len(raw_blk) == expected_bytes
        stages["raw_iq_passthrough"] = {
            "passed": ok,
            "bytes_read": len(raw_blk),
            "expected_bytes": expected_bytes,
        }
    except Exception as exc:
        ok = False
        stages["raw_iq_passthrough"] = {"passed": False, "error": str(exc)}
    all_passed = all_passed and ok

    # Stage 5: Mode 1 Live RF Heartbeat Check (optional; skipped with --skip-rf)
    if skip_rf:
        stages["live_rf_heartbeat"] = {"passed": True, "skipped": True}
    else:
        try:
            ctrl.backend.sync_config(
                BLADERF_RX_X1,
                BLADERF_FORMAT_SC16_Q11,
                16,
                FX3_SS_BLOCK_WORDS,
                4,
                RX_STREAM_TIMEOUT_MS,
            )
            ctrl.backend.enable_module(BLADERF_CHANNEL_RX0, True)
            ctrl.configure_rf_profile("+500k", gain_db=40, rf_lshift=4)
            hb_parser = FpgaStreamParser()
            hb_recs: list[FpgaHeartbeatRecord] = []
            try:
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline and not hb_recs:
                    try:
                        raw = ctrl.backend.sync_rx(FX3_SS_BLOCK_WORDS, timeout_ms=400)
                    except BladeRfError:
                        continue
                    for rec in hb_parser.feed(raw):
                        if isinstance(rec, FpgaHeartbeatRecord):
                            hb_recs.append(rec)
            finally:
                ctrl.backend.enable_module(BLADERF_CHANNEL_RX0, False)
            st = ctrl.dump_status()
            ok = (
                len(hb_recs) >= 1
                and hb_parser.crc_errors == 0
                and bool(st["pll_locked"])
            )
            stages["live_rf_heartbeat"] = {
                "passed": ok,
                "skipped": False,
                "heartbeats_received": len(hb_recs),
                "crc_errors": hb_parser.crc_errors,
                "pll_locked": st["pll_locked"],
                "core_noise_floor_u36": st["core_noise_floor_u36"],
                "sticky_rf_ovf": st["sticky_rf_ovf"],
                "sticky_pkt_drop": st["sticky_pkt_drop"],
            }
        except Exception as exc:
            ok = False
            stages["live_rf_heartbeat"] = {"passed": False, "skipped": False, "error": str(exc)}
        all_passed = all_passed and ok

    return {
        "passed": all_passed,
        "device": ctrl.backend.device_info(),
        "stages": stages,
    }


def run_rf_verify(
    ctrl: AdsbBladeRfController,
    *,
    lo_profile: str = "+4m",
    gain_db: int = 60,
    rf_lshift: int = 4,
    tap_mode: IqTapMode = IqTapMode.CONTINUOUS,
    seconds: float = 2.0,
    record_sigmf: Path | None = None,
    max_sigmf_mb: float = 128.0,
    plot_path: Path | None = None,
    sinks: FrameSinkMux | None = None,
    run_ref: bool = True,
    include_float_ref: bool = True,
    include_more1090: bool = True,
) -> dict[str, Any]:
    """Capture simultaneous live RF post-DDC IQ + on-target FPGA decodes and compare with references."""
    backend = ctrl.backend
    ctrl.verify_fpga_ids()

    rx_chunk_words = DEFAULT_CHUNK_SAMPLES if tap_mode == IqTapMode.CONTINUOUS else FX3_SS_BLOCK_WORDS
    num_bufs = 32 if tap_mode == IqTapMode.CONTINUOUS else 16
    num_xfers = 16 if tap_mode == IqTapMode.CONTINUOUS else 4

    with tempfile.TemporaryDirectory(prefix="adsb_rf_verify_") as tmp_dir:
        sigmf_prefix = record_sigmf if record_sigmf is not None else (Path(tmp_dir) / "rf_capture")
        prof = LO_PROFILES[lo_profile]
        max_bytes = int(round(max_sigmf_mb * 1024.0 * 1024.0)) if max_sigmf_mb > 0 else None
        iq_writer = SigMfIqWriter(
            sigmf_prefix,
            sample_rate_hz=8_000_000.0,
            center_freq_hz=1_090_000_000.0,
            max_bytes=max_bytes,
            extra_metadata={
                "adsb:source": "live_rf_tap",
                "adsb:lo_profile": lo_profile,
                "adsb:lo_freq_hz": prof.lo_freq_hz,
                "adsb:gain_db": gain_db,
                "adsb:rf_lshift": rf_lshift,
                "adsb:tap_mode": tap_mode.name,
            },
        )
        parser = FpgaStreamParser(fs_hz=8_000_000.0)
        fpga_frames: list[DecodedFrame] = []

        # Enable RX0 BEFORE configuring RF profile/tap mode so FX3 alt-setting sys_rst
        # does not reset adsb_csr_mailbox registers.
        ctrl.configure_rf_profile(profile_name=lo_profile, gain_db=gain_db, rf_lshift=rf_lshift)
        backend.sync_config(
            BLADERF_RX_X1,
            BLADERF_FORMAT_SC16_Q11,
            num_bufs,
            rx_chunk_words,
            num_xfers,
            RX_STREAM_TIMEOUT_MS,
        )
        backend.enable_module(BLADERF_CHANNEL_RX0, True)
        try:
            ctrl.configure_rf_profile(profile_name=lo_profile, gain_db=gain_db, rf_lshift=rf_lshift)
            pre_iq_blk = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_BLK_SENT)
            pre_iq_drop = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_DROP)
            ctrl.set_iq_tap_mode(tap_mode)

            t0 = time.monotonic()
            if tap_mode == IqTapMode.SNAPSHOT:
                time.sleep(0.015)  # Fill 8,192-sample ring (1.024 ms)
                ctrl.trigger_iq_snapshot()
                deadline = t0 + max(seconds, 1.5)
            else:
                deadline = t0 + max(seconds, 0.1)

            while time.monotonic() < deadline:
                try:
                    raw = backend.sync_rx(rx_chunk_words, timeout_ms=250)
                except BladeRfError:
                    if tap_mode == IqTapMode.SNAPSHOT and iq_writer.total_samples > 0:
                        ctrl.flush_dma_now()
                    continue
                for rec in parser.feed(raw):
                    if isinstance(rec, FpgaPacketRecord):
                        fpga_frames.append(rec.frame)
                        if sinks is not None:
                            sinks.emit(rec.frame)
                    elif isinstance(rec, FpgaIqBlockRecord):
                        keep_going = iq_writer.write_block(rec)
                        if not keep_going:
                            deadline = 0.0
                            break
                        if tap_mode == IqTapMode.SNAPSHOT and (
                            iq_writer.total_samples >= 8192 or rec.num_samples < 507
                        ):
                            deadline = 0.0
                            break

            # Stop tap and drain trailing decoded frames/IQ words already in FX3 FIFO
            ctrl.set_iq_tap_mode(IqTapMode.OFF)
            ctrl.flush_dma_now()
            drain_end = time.monotonic() + 0.35
            while time.monotonic() < drain_end:
                try:
                    raw = backend.sync_rx(rx_chunk_words, timeout_ms=120)
                except BladeRfError:
                    break
                for rec in parser.feed(raw):
                    if isinstance(rec, FpgaPacketRecord):
                        fpga_frames.append(rec.frame)
                        if sinks is not None:
                            sinks.emit(rec.frame)
                    elif isinstance(rec, FpgaIqBlockRecord):
                        iq_writer.write_block(rec)

            post_iq_blk = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_BLK_SENT)
            post_iq_drop = ctrl.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_DROP)
            st = ctrl.dump_status()
            elapsed = time.monotonic() - t0
        finally:
            backend.enable_module(BLADERF_CHANNEL_RX0, False)
            sigmf_info = iq_writer.close()

        iq = load_ci16_iq(Path(sigmf_info["data_path"]))
        rf_stats = analyze_iq_samples(iq, fs_hz=8_000_000.0)
        first_scnt = int(sigmf_info["first_sample_cnt"] or 0)

        plot_saved: str | None = None
        if plot_path is not None and len(iq) > 0:
            save_rf_diagnostic_plot(
                iq,
                8_000_000.0,
                plot_path,
                rf_stats,
                fpga_frames=fpga_frames,
                first_sample_cnt=first_scnt,
            )
            plot_saved = str(plot_path)

        ref_cmp: dict[str, Any] | None = None
        if run_ref:
            ref_cmp = run_reference_comparison(
                Path(sigmf_info["meta_path"]),
                fpga_frames,
                first_sample_cnt=first_scnt,
                fs_hz=8_000_000.0,
                lo_offset_hz=prof.core_lo_offset_hz,
                enable_dc_blocker=prof.core_enable_dc_blocker,
                enable_dc_notch=prof.core_enable_dc_notch,
                include_float_ref=include_float_ref,
                include_more1090=include_more1090,
            )

        return {
            "device": backend.device_info(),
            "config": {
                "lo_profile": lo_profile,
                "lo_freq_hz": prof.lo_freq_hz,
                "gain_db": gain_db,
                "rf_lshift": rf_lshift,
                "tap_mode": tap_mode.name,
                "elapsed_s": round(elapsed, 3),
            },
            "stream": {
                "fpga_frames_decoded": len(fpga_frames),
                "heartbeats": parser.heartbeats_ok,
                "crc_errors": parser.crc_errors,
                "iq_blocks_received": parser.iq_blocks_ok,
                "iq_samples_received": parser.iq_samples_ok,
                "fpga_iq_blk_delta": (post_iq_blk - pre_iq_blk) & 0xFFFFFFFF,
                "fpga_iq_drop_delta": (post_iq_drop - pre_iq_drop) & 0xFFFFFFFF,
                "core_noise_floor_u36": st["core_noise_floor_u36"],
                "core_trig_rx": st["core_trig_rx"],
                "sticky_rf_ovf": st["sticky_rf_ovf"],
                "sticky_pkt_drop": st["sticky_pkt_drop"],
            },
            "sigmf": sigmf_info if record_sigmf is not None else {
                "recorded": False,
                "first_sample_cnt": sigmf_info["first_sample_cnt"],
                "total_samples": sigmf_info["total_samples"],
                "duration_s": sigmf_info["duration_s"],
                "gap_count": sigmf_info["gap_count"],
                "total_dropped_samples": sigmf_info["total_dropped_samples"],
            },
            "plot": plot_saved,
            "rf_stats": rf_stats,
            "reference": ref_cmp,
        }


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="adsb-bladerf",
        description="Nuand bladeRF 1.0 x115 High-Sensitivity Coherent ADS-B Receiver CLI",
    )
    p.add_argument("--device", default=None, help="libbladeRF device specifier (optional)")
    sub = p.add_subparsers(dest="command", required=True)

    # load
    p_load = sub.add_parser("load", help="Load .rbf/.rbf.gz bitstream and verify SHELL_ID + BUILD_ID")
    p_load.add_argument(
        "bitstream",
        type=Path,
        nargs="?",
        default=None,
        help="Path to adsb_more1090x115.rbf[.gz] (defaults to local build or bundled image)",
    )

    # selftest
    p_st = sub.add_parser(
        "selftest",
        help="Run automated 5-stage hardware self-test (IDs, CSR, synthetic Mode 2 HIL, raw IQ, RF)",
    )
    _add_bitstream_args(p_st)
    p_st.add_argument(
        "--skip-rf",
        action="store_true",
        help="Skip Stage 5 live RF heartbeat check (for Mode 2 HIL without antenna)",
    )

    # rf
    p_rf = sub.add_parser("rf", help="Run live 1090 MHz RF ADS-B reception")
    _add_bitstream_args(p_rf)
    p_rf.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+4m")
    p_rf.add_argument("--gain", type=int, default=60, help="LMS6002D manual RX gain (dB)")
    p_rf.add_argument("--rf-lshift", type=int, default=4, help="12->16 bit left shift (0..4)")
    p_rf.add_argument(
        "--tap-mode",
        choices=sorted(IQ_TAP_MODE_NAMES),
        default=None,
        help="Post-DDC IQ tap mode (defaults to 'continuous' when --record-sigmf is set, else 'off')",
    )
    p_rf.add_argument(
        "--record-sigmf",
        type=Path,
        default=None,
        help="Simultaneously record post-DDC 8 Msps ci16_le IQ to <prefix>.sigmf-{meta,data}",
    )
    p_rf.add_argument(
        "--max-sigmf-mb",
        type=float,
        default=128.0,
        help="Maximum SigMF data size in MiB before cleanly stopping IQ tap (default 128 MiB ≈ 4 s; 0 = unlimited)",
    )
    p_rf.add_argument("--jsonl", type=Path, default=None)
    p_rf.add_argument("--csv", type=Path, default=None, help="Append decoded frame stats to CSV")
    p_rf.add_argument("--beast-listen", default=None, help="Beast TCP server [host]:port")
    p_rf.add_argument("--beast-connect", default=None, help="Beast TCP push host:port")
    p_rf.add_argument("--avr-listen", default=None, help="AVR ASCII TCP server [host]:port")
    p_rf.add_argument("--quiet", action="store_true")

    # rf-verify
    p_rv = sub.add_parser(
        "rf-verify",
        help="Simultaneous live RF post-DDC IQ capture + on-target decode vs reference comparison",
    )
    _add_bitstream_args(p_rv)
    p_rv.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+4m")
    p_rv.add_argument("--gain", type=int, default=60, help="LMS6002D manual RX gain (dB)")
    p_rv.add_argument("--rf-lshift", type=int, default=4, help="12->16 bit left shift (0..4)")
    p_rv.add_argument(
        "--tap-mode",
        choices=("continuous", "snapshot", "on-frame"),
        default="continuous",
        help="IQ tap mode: continuous (8 Msps USB 3.0), snapshot (1.024 ms), or on-frame (256 us/frame)",
    )
    p_rv.add_argument("--seconds", type=float, default=2.0, help="Capture duration in seconds")
    p_rv.add_argument(
        "--record-sigmf",
        type=Path,
        default=None,
        help="Save post-DDC 8 Msps ci16_le IQ capture to <prefix>.sigmf-{meta,data}",
    )
    p_rv.add_argument(
        "--max-sigmf-mb",
        type=float,
        default=128.0,
        help="Maximum SigMF data size in MiB (default 128 MiB ≈ 4 s; 0 = unlimited)",
    )
    p_rv.add_argument("--plot", type=Path, default=None, help="Save 4-panel RF diagnostic PNG")
    p_rv.add_argument("--jsonl", type=Path, default=None)
    p_rv.add_argument("--csv", type=Path, default=None)
    p_rv.add_argument("--beast-listen", default=None)
    p_rv.add_argument("--no-ref", action="store_true", help="Skip software reference decoding")
    p_rv.add_argument("--no-float-ref", action="store_true", help="Skip float64 reference decoder")
    p_rv.add_argument("--no-more1090", action="store_true", help="Skip external more1090 CLI check")
    p_rv.add_argument("--quiet", action="store_true")

    # sigmf
    p_sig = sub.add_parser("sigmf", help="Stream a local 8 Msps SigMF file into bladeRF FPGA")
    _add_bitstream_args(p_sig)
    p_sig.add_argument("meta", type=Path, help="Path to .sigmf-meta file")
    p_sig.add_argument("--sigmf-lshift", type=int, default=0, help="Sample left shift (0..4)")
    p_sig.add_argument("--pace-div", type=int, default=16, help="aclk cycles per sample (16=8 Msps)")
    p_sig.add_argument("--lo-offset-hz", type=float, default=0.0)
    p_sig.add_argument(
        "--disable-dc-notch",
        action="store_true",
        help="Disable +-2-bin DC notch (matches 1090.0 MHz clean captures such as Madrid)",
    )
    p_sig.add_argument("--max-seconds", type=float, default=None)
    p_sig.add_argument("--jsonl", type=Path, default=None)
    p_sig.add_argument("--csv", type=Path, default=None, help="Append decoded frame stats to CSV")
    p_sig.add_argument("--beast-listen", default=None)
    p_sig.add_argument("--beast-connect", default=None)
    p_sig.add_argument("--avr-listen", default=None)
    p_sig.add_argument("--verify-golden", action="store_true")
    p_sig.add_argument(
        "--compare-jsonl",
        type=Path,
        default=None,
        help="Compare hardware frames directly against a precomputed golden JSONL file",
    )
    p_sig.add_argument(
        "--loop",
        action="store_true",
        help="Continuously loop SigMF replay through the bladeRF FPGA until Ctrl+C (for tar1090/readsb)",
    )
    p_sig.add_argument(
        "--wait-beast",
        action="store_true",
        help="Wait until a Beast TCP client (e.g. readsb/tar1090) connects before starting replay",
    )
    p_sig.add_argument(
        "--tap-mode",
        choices=sorted(IQ_TAP_MODE_NAMES),
        default=None,
        help="Optional IQ tap loopback during SigMF HIL (defaults to continuous if --record-sigmf set)",
    )
    p_sig.add_argument(
        "--record-sigmf",
        type=Path,
        default=None,
        help="Record tapped IQ returned by FPGA during Mode 2 HIL to <prefix>.sigmf-{meta,data}",
    )
    p_sig.add_argument("--quiet", action="store_true")

    # run (persistent daemon)
    p_run = sub.add_parser("run", help="Persistent receiver owning USB handle + live control socket")
    _add_bitstream_args(p_run)
    p_run.add_argument("--mode", choices=("rf", "raw"), default="rf")
    p_run.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+4m")
    p_run.add_argument("--gain", type=int, default=60)
    p_run.add_argument("--rf-lshift", type=int, default=4, help="12->16 bit left shift (0..4)")
    p_run.add_argument(
        "--tap-mode",
        choices=sorted(IQ_TAP_MODE_NAMES),
        default=None,
        help="Post-DDC IQ tap mode (defaults to 'continuous' when --record-sigmf is set, else 'off')",
    )
    p_run.add_argument(
        "--record-sigmf",
        type=Path,
        default=None,
        help="Simultaneously record post-DDC 8 Msps ci16_le IQ to <prefix>.sigmf-{meta,data}",
    )
    p_run.add_argument(
        "--max-sigmf-mb",
        type=float,
        default=128.0,
        help="Maximum SigMF data size in MiB before cleanly stopping IQ tap (default 128 MiB ≈ 4 s; 0 = unlimited)",
    )
    p_run.add_argument("--jsonl", type=Path, default=None)
    p_run.add_argument("--csv", type=Path, default=None, help="Append decoded frame stats to CSV")
    p_run.add_argument("--beast-listen", default=":30005")
    p_run.add_argument("--beast-connect", default=None)
    p_run.add_argument("--avr-listen", default=None)
    p_run.add_argument("--ctrl-listen", default="127.0.0.1:30099")
    p_run.add_argument("--quiet", action="store_true")

    # ctl (live command client for `run`)
    p_ctl = sub.add_parser("ctl", help="Send live runtime command to `adsb-bladerf run` daemon")
    p_ctl.add_argument("--ctrl-addr", default="127.0.0.1:30099")
    ctl_sub = p_ctl.add_subparsers(dest="ctl_cmd", required=True)

    c_rf = ctl_sub.add_parser("rf", help="Switch daemon to live RF mode")
    c_rf.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+4m")
    c_rf.add_argument("--gain", type=int, default=60)
    c_rf.add_argument("--rf-lshift", type=int, default=4)

    c_snap = ctl_sub.add_parser(
        "snapshot",
        help="Capture a lossless 1.024 ms post-DDC IQ snapshot live without stopping daemon",
    )
    c_snap.add_argument("--out", type=Path, required=True, help="Output SigMF prefix")
    c_snap.add_argument("--plot", type=Path, default=None, help="Optional 4-panel PNG plot path")
    c_snap.add_argument("--run-ref", action="store_true", help="Run reference decoder on snapshot")
    c_snap.add_argument("--timeout", type=float, default=3.0)

    c_sig = ctl_sub.add_parser("sigmf", help="Replay SigMF file live through daemon")
    c_sig.add_argument("meta", type=Path)
    c_sig.add_argument("--sigmf-lshift", type=int, default=0)
    c_sig.add_argument("--lo-offset-hz", type=float, default=0.0)
    c_sig.add_argument("--disable-dc-notch", action="store_true")
    c_sig.add_argument("--verify-golden", action="store_true")
    c_sig.add_argument("--compare-jsonl", type=Path, default=None)

    ctl_sub.add_parser("raw", help="Switch daemon to raw IQ passthrough")
    ctl_sub.add_parser("status", help="Query live FPGA/daemon status")
    ctl_sub.add_parser("stop", help="Gracefully stop daemon")

    c_csr = ctl_sub.add_parser("csr", help="Read/write CSR via daemon")
    c_csr.add_argument("op", choices=("read", "write"))
    c_csr.add_argument("bank", type=lambda s: int(s, 0))
    c_csr.add_argument("addr", type=lambda s: int(s, 0))
    c_csr.add_argument("value", nargs="?", type=lambda s: int(s, 0))

    # csr (one-shot direct)
    p_csr = sub.add_parser("csr", help="One-shot direct CSR dump/read/write")
    csr_sub = p_csr.add_subparsers(dest="csr_cmd", required=True)
    csr_sub.add_parser("dump")
    csr_r = csr_sub.add_parser("read")
    csr_r.add_argument("bank", type=lambda s: int(s, 0))
    csr_r.add_argument("addr", type=lambda s: int(s, 0))
    csr_w = csr_sub.add_parser("write")
    csr_w.add_argument("bank", type=lambda s: int(s, 0))
    csr_w.add_argument("addr", type=lambda s: int(s, 0))
    csr_w.add_argument("value", type=lambda s: int(s, 0))

    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "ctl":
        if args.ctl_cmd == "rf":
            req: dict[str, Any] = {
                "cmd": "rf",
                "lo_profile": args.lo_profile,
                "gain": args.gain,
                "rf_lshift": args.rf_lshift,
            }
        elif args.ctl_cmd == "snapshot":
            req = {
                "cmd": "snapshot",
                "out": str(args.out),
                "plot": str(args.plot) if args.plot else None,
                "run_ref": args.run_ref,
                "timeout": args.timeout,
            }
        elif args.ctl_cmd == "sigmf":
            req = {
                "cmd": "sigmf",
                "meta": str(args.meta),
                "sigmf_lshift": args.sigmf_lshift,
                "lo_offset_hz": args.lo_offset_hz,
                "disable_dc_notch": args.disable_dc_notch,
                "verify_golden": args.verify_golden,
                "compare_jsonl": str(args.compare_jsonl) if args.compare_jsonl else None,
            }
        elif args.ctl_cmd == "csr":
            req = {
                "cmd": f"csr_{args.op}",
                "bank": args.bank,
                "addr": args.addr,
            }
            if args.op == "write":
                if args.value is None:
                    parser.error("csr write requires a value")
                req["value"] = args.value
        else:
            req = {"cmd": args.ctl_cmd}
        resp = send_control_command(args.ctrl_addr, req)
        print(json.dumps(resp, indent=2))
        return 0 if resp.get("ok") else 1

    backend, ctrl = _open_controller(args.device)
    try:
        if args.command == "load":
            info = ctrl.load_bitstream(args.bitstream)
            print(
                json.dumps(
                    {
                        "loaded": info["bitstream"],
                        "device": backend.device_info(),
                        **{k: v for k, v in info.items() if k not in ("loaded", "bitstream")},
                    },
                    indent=2,
                )
            )
            return 0

        if args.command == "selftest":
            report = run_hardware_selftest(
                ctrl,
                bitstream=args.bitstream,
                skip_rf=args.skip_rf,
                auto_load=not args.no_auto_load,
                force_reload=args.reload_fpga,
            )
            print(json.dumps(report, indent=2))
            return 0 if report["passed"] else 1

        if args.command == "csr":
            if args.csr_cmd == "dump":
                print(json.dumps(ctrl.dump_status(), indent=2))
            elif args.csr_cmd == "read":
                val = ctrl.csr_read(args.bank, args.addr)
                print(f"bank=0x{args.bank:02x} addr=0x{args.addr:02x} -> 0x{val:08x} ({val})")
            elif args.csr_cmd == "write":
                ctrl.csr_write(args.bank, args.addr, args.value)
                print(f"wrote bank=0x{args.bank:02x} addr=0x{args.addr:02x} <- 0x{args.value:08x}")
            return 0

        if args.command == "rf-verify":
            _ensure_fpga_or_log(
                ctrl,
                bitstream=args.bitstream,
                auto_load=not args.no_auto_load,
                force_reload=args.reload_fpga,
            )
            sinks = FrameSinkMux(
                jsonl_path=args.jsonl,
                csv_path=args.csv,
                beast_listen=args.beast_listen,
                quiet=args.quiet,
            )
            try:
                report = run_rf_verify(
                    ctrl,
                    lo_profile=args.lo_profile,
                    gain_db=args.gain,
                    rf_lshift=args.rf_lshift,
                    tap_mode=IQ_TAP_MODE_NAMES[args.tap_mode],
                    seconds=args.seconds,
                    record_sigmf=args.record_sigmf,
                    max_sigmf_mb=args.max_sigmf_mb,
                    plot_path=args.plot,
                    sinks=sinks,
                    run_ref=not args.no_ref,
                    include_float_ref=not args.no_float_ref,
                    include_more1090=not args.no_more1090,
                )
                print(json.dumps(report, indent=2), flush=True)
                return 0
            finally:
                sinks.close()

        if args.command == "sigmf":
            _ensure_fpga_or_log(
                ctrl,
                bitstream=args.bitstream,
                auto_load=not args.no_auto_load,
                force_reload=args.reload_fpga,
            )
            sinks = FrameSinkMux(
                jsonl_path=args.jsonl,
                csv_path=args.csv,
                beast_listen=args.beast_listen,
                beast_connect=args.beast_connect,
                avr_listen=args.avr_listen,
                quiet=args.quiet,
            )
            tap_mode_sig = (
                IQ_TAP_MODE_NAMES[args.tap_mode]
                if args.tap_mode is not None
                else (IqTapMode.CONTINUOUS if args.record_sigmf is not None else IqTapMode.OFF)
            )
            stop = threading.Event()
            signal.signal(signal.SIGINT, lambda *_: stop.set())
            signal.signal(signal.SIGTERM, lambda *_: stop.set())
            try:
                if args.wait_beast and sinks.beast_server is not None:
                    print(
                        f"Waiting for Beast TCP client on {args.beast_listen}...",
                        file=sys.stderr,
                        flush=True,
                    )
                    while not stop.is_set() and sinks.beast_server.client_count() == 0:
                        time.sleep(0.1)
                    if stop.is_set():
                        return 0
                    print("Beast TCP client connected; starting bladeRF FPGA replay.", file=sys.stderr, flush=True)

                iteration = 0
                while not stop.is_set():
                    iteration += 1
                    res = stream_sigmf_file(
                        ctrl,
                        args.meta,
                        sigmf_lshift=args.sigmf_lshift,
                        pace_div=args.pace_div,
                        lo_offset_hz=args.lo_offset_hz,
                        enable_dc_notch=not args.disable_dc_notch,
                        max_seconds=args.max_seconds,
                        on_frame=sinks.emit,
                        verify_golden=args.verify_golden,
                        compare_jsonl=args.compare_jsonl,
                        stop_event=stop,
                        tap_mode=tap_mode_sig,
                        record_sigmf=args.record_sigmf,
                    )
                    summary: dict[str, Any] = {
                        "device": backend.device_info(),
                        "samples_sent": res.samples_sent,
                        "frames_decoded": len(res.frames),
                        "heartbeats": res.heartbeats,
                        "crc_errors": res.crc_errors,
                        "elapsed_s": round(res.elapsed_s, 3),
                        "golden": res.golden_comparison,
                    }
                    if tap_mode_sig != IqTapMode.OFF:
                        summary["iq_blocks_received"] = res.iq_blocks_received
                        summary["iq_samples_received"] = res.iq_samples_received
                        summary["sigmf_capture"] = res.sigmf_capture
                    if args.loop:
                        summary["loop_iteration"] = iteration
                    print(json.dumps(summary, indent=2), flush=True)
                    if not args.loop:
                        break
                return 0
            finally:
                sinks.close()

        if args.command in ("rf", "run"):
            sinks = FrameSinkMux(
                jsonl_path=args.jsonl,
                csv_path=args.csv,
                beast_listen=args.beast_listen,
                beast_connect=args.beast_connect,
                avr_listen=args.avr_listen,
                quiet=args.quiet,
            )
            tap_mode_rf = (
                IQ_TAP_MODE_NAMES[args.tap_mode]
                if args.tap_mode is not None
                else (IqTapMode.CONTINUOUS if args.record_sigmf is not None else IqTapMode.OFF)
            )
            rx_chunk_words = (
                DEFAULT_CHUNK_SAMPLES if tap_mode_rf == IqTapMode.CONTINUOUS else FX3_SS_BLOCK_WORDS
            )
            max_sigmf_bytes = (
                int(round(args.max_sigmf_mb * 1024.0 * 1024.0)) if args.max_sigmf_mb > 0 else None
            )
            iq_writer = (
                SigMfIqWriter(
                    args.record_sigmf,
                    sample_rate_hz=8_000_000.0,
                    center_freq_hz=1_090_000_000.0,
                    max_bytes=max_sigmf_bytes,
                    extra_metadata={
                        "adsb:source": f"live_{args.command}",
                        "adsb:lo_profile": args.lo_profile,
                        "adsb:gain_db": args.gain,
                        "adsb:tap_mode": tap_mode_rf.name,
                    },
                )
                if args.record_sigmf is not None
                else None
            )
            try:
                _ensure_fpga_or_log(
                    ctrl,
                    bitstream=args.bitstream,
                    auto_load=not args.no_auto_load,
                    force_reload=args.reload_fpga,
                )

                def _apply_initial_mode() -> None:
                    if args.command == "rf" or args.mode == "rf":
                        ctrl.configure_rf_profile(
                            profile_name=args.lo_profile,
                            gain_db=args.gain,
                            rf_lshift=getattr(args, "rf_lshift", 4),
                        )
                        if tap_mode_rf != IqTapMode.OFF:
                            ctrl.set_iq_tap_mode(tap_mode_rf)
                    else:
                        ctrl.set_mode(RxMode.RAW_IQ_PASSTHROUGH, force_reset=True)

                _apply_initial_mode()

                if args.command == "run":
                    daemon = PersistentReceiverDaemon(
                        ctrl,
                        sinks,
                        ctrl_listen=args.ctrl_listen,
                        on_rx_enabled=_apply_initial_mode,
                        iq_writer=iq_writer,
                        rx_chunk_words=rx_chunk_words,
                    )
                    signal.signal(signal.SIGINT, lambda *_: daemon._stop.set())
                    signal.signal(signal.SIGTERM, lambda *_: daemon._stop.set())
                    daemon.run_forever()
                else:
                    stop = threading.Event()
                    signal.signal(signal.SIGINT, lambda *_: stop.set())
                    signal.signal(signal.SIGTERM, lambda *_: stop.set())
                    num_bufs = 32 if rx_chunk_words > FX3_SS_BLOCK_WORDS else 16
                    num_xfers = 16 if rx_chunk_words > FX3_SS_BLOCK_WORDS else 4

                    def _start_rf_rx(*, disable_first: bool = False) -> None:
                        if disable_first:
                            with contextlib.suppress(BladeRfError):
                                backend.enable_module(BLADERF_CHANNEL_RX0, False)
                        backend.sync_config(
                            BLADERF_RX_X1,
                            BLADERF_FORMAT_SC16_Q11,
                            num_bufs,
                            rx_chunk_words,
                            num_xfers,
                            RX_STREAM_TIMEOUT_MS,
                        )
                        backend.enable_module(BLADERF_CHANNEL_RX0, True)
                        _apply_initial_mode()

                    _start_rf_rx(disable_first=False)
                    st_parser = FpgaStreamParser()
                    consecutive_errors = 0
                    try:
                        while not stop.is_set():
                            try:
                                raw = backend.sync_rx(rx_chunk_words, timeout_ms=250)
                                consecutive_errors = 0
                                for rec in st_parser.feed(raw):
                                    if isinstance(rec, FpgaPacketRecord):
                                        sinks.emit(rec.frame)
                                    elif (
                                        isinstance(rec, FpgaIqBlockRecord)
                                        and iq_writer is not None
                                        and not iq_writer.write_block(rec)
                                    ):
                                        ctrl.set_iq_tap_mode(IqTapMode.OFF)
                                        iq_writer = None
                            except BladeRfError as exc:
                                consecutive_errors += 1
                                if consecutive_errors >= 8:
                                    ts = datetime.now(UTC).isoformat(timespec="seconds")
                                    print(
                                        f"[{ts}] [adsb-bladerf] RX stream stalled after "
                                        f"{consecutive_errors} consecutive error(s) ({exc}); "
                                        "restarting RX0...",
                                        file=sys.stderr,
                                        flush=True,
                                    )
                                    try:
                                        _start_rf_rx(disable_first=True)
                                        st_parser.reset_buffer()
                                        consecutive_errors = 0
                                    except BladeRfError as rec_exc:
                                        print(
                                            f"[{ts}] [adsb-bladerf] RX0 recovery failed "
                                            f"({rec_exc}); will retry.",
                                            file=sys.stderr,
                                            flush=True,
                                        )
                                        time.sleep(0.25)
                                continue
                    finally:
                        if tap_mode_rf != IqTapMode.OFF:
                            ctrl.set_iq_tap_mode(IqTapMode.OFF)
                        backend.enable_module(BLADERF_CHANNEL_RX0, False)
                        if iq_writer is not None:
                            iq_writer.close()
                return 0
            finally:
                sinks.close()
    finally:
        backend.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
