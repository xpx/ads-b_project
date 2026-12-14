"""Unified CLI & persistent runtime daemon for bladeRF 1.0 x115 ADS-B Receiver."""

from __future__ import annotations

import argparse
import json
import signal
import socket
import sys
import threading
from pathlib import Path
from typing import Any

from sim.golden_model.stage6a_framing import DecodedFrame

from .device import (
    BLADERF_CHANNEL_RX0,
    BLADERF_FORMAT_SC16_Q11,
    BLADERF_RX_X1,
    LO_PROFILES,
    AdsbBladeRfController,
    BladeRfBackend,
    BladeRfError,
    CtypesBladeRfBackend,
    RxMode,
)
from .protocol import (
    AvrTcpServer,
    BeastTcpClient,
    BeastTcpServer,
    FpgaPacketRecord,
    FpgaStreamParser,
    parse_host_port,
)
from .sigmf_streamer import FX3_SS_BLOCK_WORDS, stream_sigmf_file


class FrameSinkMux:
    """Routes decoded frames to console, optional JSONL, Beast TCP server/client, and AVR TCP."""

    def __init__(
        self,
        *,
        jsonl_path: Path | None = None,
        beast_listen: str | None = None,
        beast_connect: str | None = None,
        avr_listen: str | None = None,
        quiet: bool = False,
    ) -> None:
        self.quiet = quiet
        self._jsonl_file = jsonl_path.open("a", encoding="utf-8") if jsonl_path else None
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


class PersistentReceiverDaemon:
    """Owns the single libbladeRF USB handle while serving Beast/AVR + live JSON control socket."""

    def __init__(
        self,
        ctrl: AdsbBladeRfController,
        sinks: FrameSinkMux,
        ctrl_listen: str = "127.0.0.1:30099",
    ) -> None:
        self.ctrl = ctrl
        self.sinks = sinks
        self.ctrl_host, self.ctrl_port = parse_host_port(ctrl_listen, default_host="127.0.0.1")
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

    def handle_control_command(self, req: dict[str, Any]) -> dict[str, Any]:
        cmd = str(req.get("cmd", "")).lower()
        with self._usb_lock:
            if cmd == "status":
                st = self.ctrl.dump_status()
                st["host_frames"] = self.sinks.frame_count
                st["parser_crc_errors"] = self._parser.crc_errors
                st["parser_heartbeats"] = self._parser.heartbeats_ok
                return {"ok": True, "status": st}
            if cmd == "rf":
                prof = self.ctrl.configure_rf_profile(
                    profile_name=str(req.get("lo_profile", "+500k")),
                    gain_db=int(req.get("gain", 40)),
                    rf_lshift=int(req.get("rf_lshift", 4)),
                )
                return {"ok": True, "mode": "rf", "lo_profile": prof.name}
            if cmd == "raw":
                self.ctrl.set_mode(RxMode.RAW_IQ_PASSTHROUGH, force_reset=True)
                return {"ok": True, "mode": "raw"}
            if cmd == "csr_read":
                val = self.ctrl.csr_read(int(req["bank"]), int(req["addr"]))
                return {"ok": True, "value": val, "hex": f"0x{val:08x}"}
            if cmd == "csr_write":
                self.ctrl.csr_write(int(req["bank"]), int(req["addr"]), int(req["value"]))
                return {"ok": True}
            if cmd == "sigmf":
                meta = Path(req["meta"])
                res = stream_sigmf_file(
                    self.ctrl,
                    meta,
                    sigmf_lshift=int(req.get("sigmf_lshift", 0)),
                    pace_div=int(req.get("pace_div", 16)),
                    lo_offset_hz=float(req.get("lo_offset_hz", 0.0)),
                    max_seconds=req.get("max_seconds"),
                    on_frame=self.sinks.emit,
                    verify_golden=bool(req.get("verify_golden", False)),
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
        backend.sync_config(BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11, 32, FX3_SS_BLOCK_WORDS, 16, 500)
        backend.enable_module(BLADERF_CHANNEL_RX0, True)

        try:
            while not self._stop.is_set():
                # Acquire lock briefly for each RX poll so control commands cleanly interleave
                if not self._usb_lock.acquire(timeout=0.1):
                    continue
                try:
                    raw = backend.sync_rx(FX3_SS_BLOCK_WORDS, timeout_ms=250)
                    for rec in self._parser.feed(raw):
                        if isinstance(rec, FpgaPacketRecord):
                            self.sinks.emit(rec.frame)
                except BladeRfError:
                    pass
                finally:
                    self._usb_lock.release()
        finally:
            self._stop.set()
            backend.enable_module(BLADERF_CHANNEL_RX0, False)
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


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="adsb-bladerf",
        description="Nuand bladeRF 1.0 x115 High-Sensitivity Coherent ADS-B Receiver CLI",
    )
    p.add_argument("--device", default=None, help="libbladeRF device specifier (optional)")
    sub = p.add_subparsers(dest="command", required=True)

    # load
    p_load = sub.add_parser("load", help="Load .rbf bitstream and verify SHELL_ID + BUILD_ID")
    p_load.add_argument("bitstream", type=Path, help="Path to adsb_more1090x115.rbf")

    # rf
    p_rf = sub.add_parser("rf", help="Run live 1090 MHz RF ADS-B reception")
    p_rf.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+500k")
    p_rf.add_argument("--gain", type=int, default=40, help="LMS6002D manual RX gain (dB)")
    p_rf.add_argument("--rf-lshift", type=int, default=4, help="12->16 bit left shift (0..4)")
    p_rf.add_argument("--jsonl", type=Path, default=None)
    p_rf.add_argument("--beast-listen", default=None, help="Beast TCP server [host]:port")
    p_rf.add_argument("--beast-connect", default=None, help="Beast TCP push host:port")
    p_rf.add_argument("--avr-listen", default=None, help="AVR ASCII TCP server [host]:port")
    p_rf.add_argument("--quiet", action="store_true")

    # sigmf
    p_sig = sub.add_parser("sigmf", help="Stream a local 8 Msps SigMF file into bladeRF FPGA")
    p_sig.add_argument("meta", type=Path, help="Path to .sigmf-meta file")
    p_sig.add_argument("--sigmf-lshift", type=int, default=0, help="Sample left shift (0..4)")
    p_sig.add_argument("--pace-div", type=int, default=16, help="aclk cycles per sample (16=8 Msps)")
    p_sig.add_argument("--lo-offset-hz", type=float, default=0.0)
    p_sig.add_argument("--max-seconds", type=float, default=None)
    p_sig.add_argument("--jsonl", type=Path, default=None)
    p_sig.add_argument("--beast-listen", default=None)
    p_sig.add_argument("--beast-connect", default=None)
    p_sig.add_argument("--avr-listen", default=None)
    p_sig.add_argument("--verify-golden", action="store_true")
    p_sig.add_argument("--quiet", action="store_true")

    # run (persistent daemon)
    p_run = sub.add_parser("run", help="Persistent receiver owning USB handle + live control socket")
    p_run.add_argument("--mode", choices=("rf", "raw"), default="rf")
    p_run.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+500k")
    p_run.add_argument("--gain", type=int, default=40)
    p_run.add_argument("--jsonl", type=Path, default=None)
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
    c_rf.add_argument("--lo-profile", choices=sorted(LO_PROFILES), default="+500k")
    c_rf.add_argument("--gain", type=int, default=40)
    c_rf.add_argument("--rf-lshift", type=int, default=4)

    c_sig = ctl_sub.add_parser("sigmf", help="Replay SigMF file live through daemon")
    c_sig.add_argument("meta", type=Path)
    c_sig.add_argument("--sigmf-lshift", type=int, default=0)
    c_sig.add_argument("--lo-offset-hz", type=float, default=0.0)
    c_sig.add_argument("--verify-golden", action="store_true")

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
        elif args.ctl_cmd == "sigmf":
            req = {
                "cmd": "sigmf",
                "meta": str(args.meta),
                "sigmf_lshift": args.sigmf_lshift,
                "lo_offset_hz": args.lo_offset_hz,
                "verify_golden": args.verify_golden,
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
            backend.load_fpga(args.bitstream)
            ids = ctrl.verify_fpga_ids()
            print(json.dumps({"loaded": str(args.bitstream), **ids}, indent=2))
            return 0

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

        if args.command == "sigmf":
            sinks = FrameSinkMux(
                jsonl_path=args.jsonl,
                beast_listen=args.beast_listen,
                beast_connect=args.beast_connect,
                avr_listen=args.avr_listen,
                quiet=args.quiet,
            )
            try:
                res = stream_sigmf_file(
                    ctrl,
                    args.meta,
                    sigmf_lshift=args.sigmf_lshift,
                    pace_div=args.pace_div,
                    lo_offset_hz=args.lo_offset_hz,
                    max_seconds=args.max_seconds,
                    on_frame=sinks.emit,
                    verify_golden=args.verify_golden,
                )
                print(
                    json.dumps(
                        {
                            "samples_sent": res.samples_sent,
                            "frames_decoded": len(res.frames),
                            "heartbeats": res.heartbeats,
                            "crc_errors": res.crc_errors,
                            "elapsed_s": round(res.elapsed_s, 3),
                            "golden": res.golden_comparison,
                        },
                        indent=2,
                    )
                )
                return 0
            finally:
                sinks.close()

        if args.command in ("rf", "run"):
            sinks = FrameSinkMux(
                jsonl_path=args.jsonl,
                beast_listen=args.beast_listen,
                beast_connect=args.beast_connect,
                avr_listen=args.avr_listen,
                quiet=args.quiet,
            )
            try:
                ctrl.verify_fpga_ids()
                if args.command == "rf" or args.mode == "rf":
                    ctrl.configure_rf_profile(
                        profile_name=args.lo_profile,
                        gain_db=args.gain,
                        rf_lshift=getattr(args, "rf_lshift", 4),
                    )
                else:
                    ctrl.set_mode(RxMode.RAW_IQ_PASSTHROUGH, force_reset=True)

                if args.command == "run":
                    daemon = PersistentReceiverDaemon(ctrl, sinks, ctrl_listen=args.ctrl_listen)
                    signal.signal(signal.SIGINT, lambda *_: daemon._stop.set())
                    signal.signal(signal.SIGTERM, lambda *_: daemon._stop.set())
                    daemon.run_forever()
                else:
                    stop = threading.Event()
                    signal.signal(signal.SIGINT, lambda *_: stop.set())
                    signal.signal(signal.SIGTERM, lambda *_: stop.set())
                    backend.sync_config(
                        BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11, 32, FX3_SS_BLOCK_WORDS, 16, 500
                    )
                    backend.enable_module(BLADERF_CHANNEL_RX0, True)
                    st_parser = FpgaStreamParser()
                    try:
                        while not stop.is_set():
                            try:
                                raw = backend.sync_rx(FX3_SS_BLOCK_WORDS, timeout_ms=250)
                                for rec in st_parser.feed(raw):
                                    if isinstance(rec, FpgaPacketRecord):
                                        sinks.emit(rec.frame)
                            except BladeRfError:
                                continue
                    finally:
                        backend.enable_module(BLADERF_CHANNEL_RX0, False)
                return 0
            finally:
                sinks.close()
    finally:
        backend.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
