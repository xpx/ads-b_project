"""Streaming parser for bladeRF x115 16-word CRC-32 FPGA records + Mode-S Beast/AVR TCP."""

from __future__ import annotations

import contextlib
import logging
import socket
import struct
import threading
import time
import zlib
from collections.abc import Iterable
from dataclasses import dataclass

from sw.golden_model.stage6a_framing import DecodedFrame

logger = logging.getLogger(__name__)

ADSB_RECORD_MAGIC = 0x41445342  # "ADSB"
RECORD_TYPE_DATA = 0x01
RECORD_TYPE_HEARTBEAT = 0x02
RECORD_TYPE_IQ_BLOCK = 0x03
RECORD_WORDS = 16
RECORD_BYTES = RECORD_WORDS * 4
IQ_BLOCK_MAX_SAMPLES = 1015
IQ_BLOCK_HDR_BYTES = 16

_PACK_4U32 = struct.Struct("<4I")
_PACK_15U32 = struct.Struct("<15I")
_PACK_16U32 = struct.Struct("<16I")


@dataclass(frozen=True)
class FpgaPacketRecord:
    """Validated 16-word ADS-B decoded frame record from adsb_frame_packetizer."""

    rec_seq: int
    active_mode: int
    shell_flags: int
    frame: DecodedFrame
    shell_sample_cnt_lo: int
    shell_status_word: int
    rf_ovf_cnt_lo: int
    pkt_drop_cnt_lo: int
    ddc_enable: bool
    pll_locked: bool


@dataclass(frozen=True)
class FpgaHeartbeatRecord:
    """Validated 16-word periodic heartbeat/telemetry record from adsb_frame_packetizer."""

    rec_seq: int
    active_mode: int
    shell_flags: int
    shell_sample_cnt: int
    shell_status_word: int
    rf_ovf_cnt: int
    pkt_drop_cnt: int
    ddc_enable: bool
    pll_locked: bool


@dataclass(frozen=True)
class FpgaIqBlockRecord:
    """Validated variable-length post-DDC IQ block record (RECORD_TYPE_IQ_BLOCK = 0x03)."""

    rec_seq: int
    active_mode: int
    tap_mode: int
    shell_flags: int
    first_sample_cnt: int
    num_samples: int
    samples_bytes: bytes


def compute_record_crc32(words_0_to_14: Iterable[int]) -> int:
    """Compute IEEE 802.3 CRC-32 over Words 0..14 (little-endian), matching RTL crc32_step_word."""
    w = [int(x) & 0xFFFFFFFF for x in words_0_to_14]
    if len(w) != 15:
        raise ValueError(f"Expected 15 words, got {len(w)}")
    return zlib.crc32(_PACK_15U32.pack(*w)) & 0xFFFFFFFF


def pack_fpga_record(
    rec_type: int,
    rec_seq: int,
    active_mode: int = 1,
    shell_flags: int = 0x3,
    frame: DecodedFrame | None = None,
    shell_sample_cnt: int = 0,
    rf_ovf_cnt: int = 0,
    pkt_drop_cnt: int = 0,
    ddc_enable: bool = True,
    pll_locked: bool = True,
) -> bytes:
    """Pack a 16-word (64-byte) FPGA record with valid magic and IEEE 802.3 CRC-32."""
    w0 = ADSB_RECORD_MAGIC
    w1 = (
        ((rec_type & 0xFF) << 24)
        | ((active_mode & 0x0F) << 20)
        | ((shell_flags & 0x0F) << 16)
        | (rec_seq & 0xFFFF)
    )
    if rec_type == RECORD_TYPE_DATA:
        if frame is None:
            raise ValueError("frame is required for RECORD_TYPE_DATA")
        beats = frame.pack_beats()
        w12 = 0
        w13 = 0
        w14 = 0
    else:
        beats = (0, 0, 0, 0, 0, 0, 0, 0)
        w12 = (shell_sample_cnt >> 32) & 0xFFFF
        w13 = rf_ovf_cnt & 0xFFFFFFFF
        w14 = pkt_drop_cnt & 0xFFFFFFFF

    w10 = shell_sample_cnt & 0xFFFFFFFF
    w11 = (
        ((rf_ovf_cnt & 0xFF) << 24)
        | ((pkt_drop_cnt & 0xFF) << 16)
        | ((1 if ddc_enable else 0) << 15)
        | ((1 if pll_locked else 0) << 14)
        | ((active_mode & 0x3) << 12)
    )
    words15 = [w0, w1, *beats, w10, w11, w12, w13, w14]
    crc = compute_record_crc32(words15)
    return _PACK_16U32.pack(*words15, crc)


def pack_iq_block_record(
    samples_bytes: bytes,
    *,
    rec_seq: int = 0,
    active_mode: int = 1,
    tap_mode: int = 1,
    shell_flags: int = 0x3,
    first_sample_cnt: int = 0,
) -> bytes:
    """Pack a variable-length REC_IQ_BLOCK (0x03) record with valid magic and IEEE 802.3 CRC-32."""
    if len(samples_bytes) == 0 or (len(samples_bytes) % 4) != 0:
        raise ValueError("samples_bytes must be a non-empty multiple of 4 bytes (ci16_le)")
    num_samples = len(samples_bytes) // 4
    if num_samples > IQ_BLOCK_MAX_SAMPLES:
        raise ValueError(f"num_samples {num_samples} exceeds IQ_BLOCK_MAX_SAMPLES ({IQ_BLOCK_MAX_SAMPLES})")
    w0 = ADSB_RECORD_MAGIC
    w1 = (
        (RECORD_TYPE_IQ_BLOCK << 24)
        | ((tap_mode & 0x3) << 22)
        | ((active_mode & 0x3) << 20)
        | ((shell_flags & 0xF) << 16)
        | (rec_seq & 0xFFFF)
    )
    w2 = first_sample_cnt & 0xFFFFFFFF
    w3 = ((num_samples & 0xFFFF) << 16) | ((first_sample_cnt >> 32) & 0xFFFF)
    body = _PACK_4U32.pack(w0, w1, w2, w3) + samples_bytes
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return body + struct.pack("<I", crc)


class FpgaStreamParser:
    """Self-synchronizing parser for 32-bit little-endian USB RX streams from bladeRF x115."""

    def __init__(self, fs_hz: float = 8_000_000.0) -> None:
        self.fs_hz = fs_hz
        self._buf = bytearray()
        self.records_ok: int = 0
        self.heartbeats_ok: int = 0
        self.iq_blocks_ok: int = 0
        self.iq_samples_ok: int = 0
        self.crc_errors: int = 0
        self.padding_words_skipped: int = 0
        self.resync_bytes_skipped: int = 0

    def reset(self) -> None:
        self._buf.clear()

    def reset_buffer(self) -> None:
        """Discard any incomplete trailing bytes after an RX stream restart."""
        self._buf.clear()

    def feed(
        self, data: bytes | bytearray | memoryview
    ) -> list[FpgaPacketRecord | FpgaHeartbeatRecord | FpgaIqBlockRecord]:
        """Feed raw bytes from bladerf_sync_rx() and return all validated records."""
        self._buf.extend(data)
        out: list[FpgaPacketRecord | FpgaHeartbeatRecord | FpgaIqBlockRecord] = []

        # Keep scanning on 4-byte word boundaries (and byte-level resync if misaligned)
        pos = 0
        buf = self._buf
        n = len(buf)
        magic_bytes = struct.pack("<I", ADSB_RECORD_MAGIC)

        while pos + 4 <= n:
            word = struct.unpack_from("<I", buf, pos)[0]
            if word == 0:
                self.padding_words_skipped += 1
                pos += 4
                continue

            if word != ADSB_RECORD_MAGIC:
                # Search forward for next magic byte sequence
                found = buf.find(magic_bytes, pos + 1)
                if found == -1:
                    # Keep last 3 bytes in case magic straddles chunk boundary
                    skip = max(0, n - 3 - pos)
                    self.resync_bytes_skipped += skip
                    pos += skip
                    break
                self.resync_bytes_skipped += found - pos
                pos = found
                continue

            if pos + 8 > n:
                break

            w1 = struct.unpack_from("<I", buf, pos + 4)[0]
            rec_type = (w1 >> 24) & 0xFF

            if rec_type == RECORD_TYPE_IQ_BLOCK:
                if pos + IQ_BLOCK_HDR_BYTES > n:
                    break
                _, _, w2, w3 = _PACK_4U32.unpack_from(buf, pos)
                num_samples = (w3 >> 16) & 0xFFFF
                if num_samples == 0 or num_samples > IQ_BLOCK_MAX_SAMPLES:
                    self.crc_errors += 1
                    pos += 4
                    continue
                total_bytes = IQ_BLOCK_HDR_BYTES + (num_samples * 4) + 4
                if pos + total_bytes > n:
                    # Wait for remaining bytes of this IQ block
                    break
                expected_crc = (
                    zlib.crc32(memoryview(buf)[pos : pos + total_bytes - 4]) & 0xFFFFFFFF
                )
                got_crc = struct.unpack_from("<I", buf, pos + total_bytes - 4)[0]
                if got_crc != expected_crc:
                    self.crc_errors += 1
                    pos += 4
                    continue

                tap_mode = (w1 >> 22) & 0x3
                active_mode = (w1 >> 20) & 0x3
                shell_flags = (w1 >> 16) & 0xF
                rec_seq = w1 & 0xFFFF
                first_scnt = ((w3 & 0xFFFF) << 32) | w2
                samples_bytes = bytes(buf[pos + IQ_BLOCK_HDR_BYTES : pos + total_bytes - 4])
                out.append(
                    FpgaIqBlockRecord(
                        rec_seq=rec_seq,
                        active_mode=active_mode,
                        tap_mode=tap_mode,
                        shell_flags=shell_flags,
                        first_sample_cnt=first_scnt,
                        num_samples=num_samples,
                        samples_bytes=samples_bytes,
                    )
                )
                self.iq_blocks_ok += 1
                self.iq_samples_ok += num_samples
                pos += total_bytes
                continue

            if rec_type not in (RECORD_TYPE_DATA, RECORD_TYPE_HEARTBEAT):
                self.crc_errors += 1
                pos += 4
                continue

            if pos + RECORD_BYTES > n:
                # Wait for more bytes to complete the 64-byte record
                break

            words = _PACK_16U32.unpack_from(buf, pos)
            expected_crc = zlib.crc32(memoryview(buf)[pos : pos + 60]) & 0xFFFFFFFF
            if words[15] != expected_crc:
                self.crc_errors += 1
                # Advance past this false magic match and continue resyncing
                pos += 4
                continue

            active_mode = (words[1] >> 20) & 0x0F
            shell_flags = (words[1] >> 16) & 0x0F
            rec_seq = words[1] & 0xFFFF
            w10 = words[10]
            w11 = words[11]
            rf_ovf_lo = (w11 >> 24) & 0xFF
            pkt_drop_lo = (w11 >> 16) & 0xFF
            ddc_en = bool((w11 >> 15) & 1)
            pll_ok = bool((w11 >> 14) & 1)

            if rec_type == RECORD_TYPE_DATA:
                frame = DecodedFrame.unpack_beats(words[2:10], fs_hz=self.fs_hz)
                out.append(
                    FpgaPacketRecord(
                        rec_seq=rec_seq,
                        active_mode=active_mode,
                        shell_flags=shell_flags,
                        frame=frame,
                        shell_sample_cnt_lo=w10,
                        shell_status_word=w11,
                        rf_ovf_cnt_lo=rf_ovf_lo,
                        pkt_drop_cnt_lo=pkt_drop_lo,
                        ddc_enable=ddc_en,
                        pll_locked=pll_ok,
                    )
                )
                self.records_ok += 1
            else:
                sample_cnt = ((words[12] & 0xFFFF) << 32) | w10
                out.append(
                    FpgaHeartbeatRecord(
                        rec_seq=rec_seq,
                        active_mode=active_mode,
                        shell_flags=shell_flags,
                        shell_sample_cnt=sample_cnt,
                        shell_status_word=w11,
                        rf_ovf_cnt=words[13],
                        pkt_drop_cnt=words[14],
                        ddc_enable=ddc_en,
                        pll_locked=pll_ok,
                    )
                )
                self.heartbeats_ok += 1

            pos += RECORD_BYTES

        if pos > 0:
            del self._buf[:pos]

        return out


def cn0_to_beast_signal(cn0_dbhz: float) -> int:
    """Map C/N0 (dB-Hz, ~58..98 dB-Hz) monotonically into Mode-S Beast signal byte (1..255)."""
    # Beast signal byte 0 is reserved by some parsers; clamp to [1, 255]
    scaled = int(round((cn0_dbhz - 55.0) * (254.0 / 45.0))) + 1
    return max(1, min(255, scaled))


def toa_to_mlat_12mhz(toa_samples_uq48_16: int) -> int:
    """Convert 8 MHz UQ48.16 TOA exactly to 48-bit 12 MHz Mode-S Beast MLAT ticks.

    12 MHz / 8 MHz = 3 / 2 exact. With UQ48.16 fixed-point representation:
      ticks = round((toa_uq48_16 / 2^16) * (3 / 2)) = (toa_uq48_16 * 3 + 2^16) >> 17.
    """
    ticks = ((int(toa_samples_uq48_16) * 3) + (1 << 16)) >> 17
    return ticks & ((1 << 48) - 1)


def _beast_escape(raw: bytes) -> bytes:
    """Apply Mode-S Beast 0x1A byte-stuffing to payload body (after leading 0x1A type)."""
    return raw.replace(b"\x1a", b"\x1a\x1a")


def encode_beast_frame(frame: DecodedFrame) -> bytes:
    """Encode a 112-bit Extended Squitter DecodedFrame as Mode-S Beast binary (0x1A '3')."""
    mlat_48 = toa_to_mlat_12mhz(frame.toa_samples_uq48_16)
    sig_u8 = cn0_to_beast_signal(frame.cn0_dbhz)
    payload_14 = frame.payload_112.to_bytes(14, byteorder="big", signed=False)
    body = mlat_48.to_bytes(6, byteorder="big", signed=False) + bytes([sig_u8]) + payload_14
    return b"\x1a3" + _beast_escape(body)


def encode_avr_frame(frame: DecodedFrame) -> bytes:
    """Encode a DecodedFrame in standard Mode-S AVR ASCII format (*<28-hex>;\\n)."""
    return f"*{frame.payload_hex};\n".encode("ascii")


def parse_host_port(spec: str, default_host: str = "0.0.0.0") -> tuple[str, int]:
    """Parse ':30005' or '127.0.0.1:30005' into (host, port)."""
    s = spec.strip()
    if s.startswith(":"):
        return default_host, int(s[1:])
    if ":" not in s:
        raise ValueError(f"Expected [host]:port, got {spec!r}")
    host, port_s = s.rsplit(":", 1)
    return (host or default_host), int(port_s)


class _BroadcastTcpServer:
    """Multi-client non-blocking TCP broadcast server (base for Beast & AVR outputs)."""

    def __init__(self, host: str, port: int, name: str) -> None:
        self.host = host
        self.port = port
        self.name = name
        self._sock: socket.socket | None = None
        self._clients: list[socket.socket] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def bound_port(self) -> int:
        if self._sock is None:
            return self.port
        return int(self._sock.getsockname()[1])

    def start(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(16)
        srv.settimeout(0.25)
        self._sock = srv
        self._stop.clear()
        self._thread = threading.Thread(target=self._accept_loop, name=self.name, daemon=True)
        self._thread.start()

    def _accept_loop(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                conn, _addr = self._sock.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.setblocking(False)
                with self._lock:
                    self._clients.append(conn)
            except TimeoutError:
                continue
            except OSError:
                break

    def broadcast(self, payload: bytes) -> None:
        dead: list[socket.socket] = []
        with self._lock:
            for c in self._clients:
                try:
                    c.sendall(payload)
                except (BlockingIOError, OSError):
                    dead.append(c)
            for c in dead:
                with contextlib.suppress(OSError):
                    c.close()
                if c in self._clients:
                    self._clients.remove(c)

    def client_count(self) -> int:
        with self._lock:
            return len(self._clients)

    def stop(self) -> None:
        self._stop.set()
        if self._sock is not None:
            with contextlib.suppress(OSError):
                self._sock.close()
            self._sock = None
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        with self._lock:
            for c in self._clients:
                with contextlib.suppress(OSError):
                    c.close()
            self._clients.clear()


class BeastTcpServer(_BroadcastTcpServer):
    """Multi-client Mode-S Beast binary TCP server (compatible with readsb/tar1090/dump1090)."""

    def __init__(self, host: str = "0.0.0.0", port: int = 30005) -> None:
        super().__init__(host=host, port=port, name="beast-tcp-server")

    def send_frame(self, frame: DecodedFrame) -> None:
        self.broadcast(encode_beast_frame(frame))


class AvrTcpServer(_BroadcastTcpServer):
    """Multi-client Mode-S AVR ASCII TCP server."""

    def __init__(self, host: str = "0.0.0.0", port: int = 30002) -> None:
        super().__init__(host=host, port=port, name="avr-tcp-server")

    def send_frame(self, frame: DecodedFrame) -> None:
        self.broadcast(encode_avr_frame(frame))


class BeastTcpClient:
    """Auto-reconnecting Mode-S Beast binary TCP push client (e.g. --beast-connect host:30004)."""

    def __init__(self, host: str, port: int, reconnect_delay_s: float = 2.0) -> None:
        self.host = host
        self.port = port
        self.reconnect_delay_s = reconnect_delay_s
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self._last_attempt = 0.0

    def _ensure_connected(self) -> socket.socket | None:
        if self._sock is not None:
            return self._sock
        now = time.monotonic()
        if now - self._last_attempt < self.reconnect_delay_s:
            return None
        self._last_attempt = now
        try:
            s = socket.create_connection((self.host, self.port), timeout=1.0)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(0.5)
            self._sock = s
            return s
        except OSError:
            return None

    def send_frame(self, frame: DecodedFrame) -> bool:
        data = encode_beast_frame(frame)
        with self._lock:
            s = self._ensure_connected()
            if s is None:
                return False
            try:
                s.sendall(data)
                return True
            except OSError:
                with contextlib.suppress(OSError):
                    s.close()
                self._sock = None
                return False

    def close(self) -> None:
        with self._lock:
            if self._sock is not None:
                with contextlib.suppress(OSError):
                    self._sock.close()
                self._sock = None
