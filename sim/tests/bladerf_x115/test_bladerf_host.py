"""Unit tests for bladeRF x115 host protocol, Beast/AVR TCP, CSR mailbox, SigMF streamer, and Quartus checker."""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from host.bladerf_adsb.cli import FrameSinkMux, PersistentReceiverDaemon, send_control_command
from host.bladerf_adsb.device import (
    ADSB_CORE_BUILD_ID,
    BANK_CORE,
    BANK_SHELL,
    CORE_REG_BAND_CFG,
    CORE_REG_BUILD_ID,
    CORE_REG_CTRL,
    CORE_REG_LO_OFFSET_Q1_31,
    MAILBOX_MAGIC_BYTE,
    SHELL_ID_MAGIC,
    SHELL_REG_CTRL,
    SHELL_REG_ID,
    SHELL_REG_SIGMF_PACE,
    SHELL_REG_STATUS,
    AdsbBladeRfController,
    BladeRfError,
    RxMode,
)
from host.bladerf_adsb.protocol import (
    RECORD_TYPE_DATA,
    RECORD_TYPE_HEARTBEAT,
    AvrTcpServer,
    BeastTcpClient,
    BeastTcpServer,
    FpgaHeartbeatRecord,
    FpgaPacketRecord,
    FpgaStreamParser,
    encode_avr_frame,
    encode_beast_frame,
    pack_fpga_record,
    toa_to_mlat_12mhz,
)
from host.bladerf_adsb.sigmf_streamer import (
    FX3_SS_BLOCK_WORDS,
    iter_sigmf_ci16_chunks,
    load_sigmf_metadata,
    stream_sigmf_file,
)
from sim.golden_model.stage6a_framing import DecodedFrame
from targets.bladerf_x115.check_quartus_reports import (
    QuartusGateThresholds,
    collect_metrics,
    evaluate_gates,
)


class MockBladeRfBackend:
    """In-memory mock of libbladeRF + expansion_gpio CSR mailbox for offline testing."""

    def __init__(self) -> None:
        self.opened = False
        self.loaded_rbf: Path | None = None
        self.rf_cfg: dict[str, int] = {}
        self.enabled: dict[int, bool] = {}
        self.gpio_dir = 0
        self.gpio_out = 0
        self.gpio_in = SHELL_ID_MAGIC
        self._last_toggle = 0
        self.tx_chunks: list[bytes] = []
        self.rx_queue: list[bytes] = []

        self.core_regs: dict[int, int] = {
            CORE_REG_CTRL: 0x7F,
            CORE_REG_BAND_CFG: (2 << 24) | (246 << 12),
            CORE_REG_LO_OFFSET_Q1_31: 0,
            CORE_REG_BUILD_ID: ADSB_CORE_BUILD_ID,
        }
        self.shell_regs: dict[int, int] = {
            SHELL_REG_ID: SHELL_ID_MAGIC,
            SHELL_REG_CTRL: (4 << 8) | (1 << 3) | (1 << 2) | 1,
            SHELL_REG_SIGMF_PACE: 16,
            SHELL_REG_STATUS: (1 << 2) | 1,  # active_mode=1, pll_locked=1
        }

    def open(self, device_spec: str | None = None) -> None:
        self.opened = True

    def close(self) -> None:
        self.opened = False

    def load_fpga(self, rbf_path: Path) -> None:
        self.loaded_rbf = rbf_path

    def set_frequency(self, channel: int, freq_hz: int) -> None:
        self.rf_cfg["freq_hz"] = freq_hz

    def set_sample_rate(self, channel: int, rate_hz: int) -> int:
        self.rf_cfg["rate_hz"] = rate_hz
        return rate_hz

    def set_bandwidth(self, channel: int, bw_hz: int) -> int:
        self.rf_cfg["bw_hz"] = bw_hz
        return bw_hz

    def set_gain_mode(self, channel: int, mode: int) -> None:
        self.rf_cfg["gain_mode"] = mode

    def set_gain(self, channel: int, gain_db: int) -> None:
        self.rf_cfg["gain_db"] = gain_db

    def expansion_gpio_dir_read(self) -> int:
        return self.gpio_dir

    def expansion_gpio_dir_write(self, val: int) -> None:
        self.gpio_dir = val & 0xFFFFFFFF
        magic = (val >> 24) & 0xFF
        tog = (val >> 22) & 1
        if magic == MAILBOX_MAGIC_BYTE and tog != self._last_toggle:
            self._last_toggle = tog
            is_wr = bool((val >> 23) & 1)
            bank = (val >> 8) & 0xFF
            addr = val & 0xFC
            regs = self.core_regs if bank == BANK_CORE else self.shell_regs
            if is_wr:
                if bank == BANK_SHELL and addr == SHELL_REG_CTRL:
                    # Mask W1P bits and reflect active mode in SHELL_STATUS
                    mode = self.gpio_out & 0x3
                    regs[addr] = self.gpio_out & ~(0x3 << 4)
                    self.shell_regs[SHELL_REG_STATUS] = (
                        (self.shell_regs[SHELL_REG_STATUS] & ~(0x3 << 2)) | (mode << 2)
                    )
                else:
                    regs[addr] = self.gpio_out
                self.gpio_in = self.gpio_out
            else:
                self.gpio_in = regs.get(addr, 0)

    def expansion_gpio_read(self) -> int:
        return self.gpio_in

    def expansion_gpio_write(self, val: int) -> None:
        self.gpio_out = val & 0xFFFFFFFF

    def sync_config(self, layout: int, fmt: int, num_buffers: int, buffer_size: int, num_transfers: int, stream_timeout_ms: int) -> None:
        pass

    def enable_module(self, channel: int, enable: bool) -> None:
        self.enabled[channel] = enable

    def sync_rx(self, num_samples: int, timeout_ms: int = 1000) -> bytes:
        if self.rx_queue:
            return self.rx_queue.pop(0)
        time.sleep(0.01)
        return bytes(num_samples * 4)

    def sync_tx(self, samples_bytes: bytes, timeout_ms: int = 5000) -> None:
        self.tx_chunks.append(samples_bytes)


def _sample_frame(payload_hex: str = "8d1a1a2299441a00112233445566") -> DecodedFrame:
    return DecodedFrame(
        payload_112=int(payload_hex, 16),
        err_bits=1,
        df=17,
        icao_hit=True,
        shift_ambig=False,
        iq_ovf=False,
        trig_ovf=False,
        toa_samples_uq48_16=(1000 << 16) + 0x8000,  # 1000.5 samples @ 8 MHz -> 1500.75 -> 1501 ticks @ 12 MHz
        freq_norm_q1_31=int(round((12345.0 / 8_000_000.0) * (1 << 31))),
        cn0_dbhz_q8_8=int(round(75.5 * 256.0)),
        seq_num=42,
    )


def test_fpga_protocol_parser_crc_resync_and_heartbeat() -> None:
    fr = _sample_frame()
    pkt = pack_fpga_record(RECORD_TYPE_DATA, rec_seq=7, active_mode=1, frame=fr, shell_sample_cnt=123456)
    hb = pack_fpga_record(
        RECORD_TYPE_HEARTBEAT,
        rec_seq=8,
        active_mode=2,
        shell_sample_cnt=(3 << 32) | 0xCAFEBABE,
        rf_ovf_cnt=2,
        pkt_drop_cnt=1,
    )
    bad = bytearray(pkt)
    bad[20] ^= 0xFF  # Corrupt payload byte -> CRC-32 error

    stream = (
        bytes(16)                     # Leading 4 zero padding words
        + b"\xDE\xAD\xBE\xEF\x99"     # Unaligned garbage
        + bytes(bad)                  # Corrupted record
        + bytes(8)                    # Padding
        + pkt                         # Valid ADS-B record
        + hb                          # Valid heartbeat record
        + bytes(32)                   # Trailing DMA padding
    )

    parser = FpgaStreamParser()
    # Feed byte-by-byte / small odd chunks to verify boundary handling
    recs = []
    for i in range(0, len(stream), 13):
        recs.extend(parser.feed(stream[i : i + 13]))

    assert parser.crc_errors == 1
    assert parser.records_ok == 1
    assert parser.heartbeats_ok == 1
    assert len(recs) == 2
    assert isinstance(recs[0], FpgaPacketRecord)
    assert recs[0].rec_seq == 7
    assert recs[0].frame == fr
    assert isinstance(recs[1], FpgaHeartbeatRecord)
    assert recs[1].rec_seq == 8
    assert recs[1].shell_sample_cnt == ((3 << 32) | 0xCAFEBABE)
    assert recs[1].rf_ovf_cnt == 2
    assert recs[1].pkt_drop_cnt == 1


def test_beast_and_avr_encoding_and_tcp_servers() -> None:
    fr = _sample_frame()  # Contains 0x1A bytes in payload to test Beast byte-stuffing
    assert toa_to_mlat_12mhz(fr.toa_samples_uq48_16) == 1501

    beast = encode_beast_frame(fr)
    assert beast[:2] == b"\x1a3"
    # Unstuff body and verify exact 6 + 1 + 14 = 21 bytes
    unstuffed = beast[2:].replace(b"\x1a\x1a", b"\x1a")
    assert len(unstuffed) == 21
    assert int.from_bytes(unstuffed[:6], "big") == 1501
    assert 1 <= unstuffed[6] <= 255
    assert unstuffed[7:] == fr.payload_112.to_bytes(14, "big")

    avr = encode_avr_frame(fr)
    assert avr == f"*{fr.payload_hex};\n".encode("ascii")

    # Test BeastTcpServer + BeastTcpClient + AvrTcpServer loopback
    beast_srv = BeastTcpServer("127.0.0.1", 0)
    avr_srv = AvrTcpServer("127.0.0.1", 0)
    beast_srv.start()
    avr_srv.start()
    try:
        with socket.create_connection(("127.0.0.1", beast_srv.bound_port), timeout=2.0) as bc, \
             socket.create_connection(("127.0.0.1", avr_srv.bound_port), timeout=2.0) as ac:
            bc.settimeout(2.0)
            ac.settimeout(2.0)
            for _ in range(20):
                if beast_srv.client_count() >= 1 and avr_srv.client_count() >= 1:
                    break
                time.sleep(0.02)
            beast_srv.send_frame(fr)
            avr_srv.send_frame(fr)
            assert bc.recv(256) == beast
            assert ac.recv(256) == avr
    finally:
        beast_srv.stop()
        avr_srv.stop()

    # Test BeastTcpClient pushing into a mock listener
    got: list[bytes] = []
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    def _accept() -> None:
        conn, _ = srv.accept()
        with conn:
            got.append(conn.recv(256))

    t = threading.Thread(target=_accept, daemon=True)
    t.start()
    cli = BeastTcpClient("127.0.0.1", port, reconnect_delay_s=0.05)
    try:
        assert cli.send_frame(fr) is True
        t.join(timeout=2.0)
        assert got == [beast]
    finally:
        cli.close()
        srv.close()


def test_controller_csr_mailbox_and_lo_profiles() -> None:
    backend = MockBladeRfBackend()
    ctrl = AdsbBladeRfController(backend)

    ids = ctrl.verify_fpga_ids()
    assert ids["shell_id"] == f"0x{SHELL_ID_MAGIC:08x}"
    assert ids["core_build_id"] == f"0x{ADSB_CORE_BUILD_ID:08x}"
    assert ids["pll_locked"] is True

    # Test all 4 coordinated LO profiles
    for name in ("+500k", "+4m", "-4m", "direct8m"):
        prof = ctrl.configure_rf_profile(name, gain_db=42)
        assert backend.rf_cfg["freq_hz"] == prof.lo_freq_hz
        assert backend.rf_cfg["rate_hz"] == prof.adc_sample_rate_hz
        assert backend.rf_cfg["bw_hz"] == prof.lms_bandwidth_hz
        assert backend.rf_cfg["gain_db"] == 42
        core_ctrl = ctrl.csr_read(BANK_CORE, CORE_REG_CTRL)
        assert bool(core_ctrl & 1) == prof.core_enable_dc_blocker
        assert bool((core_ctrl >> 1) & 1) == prof.core_enable_dc_notch
        shell_ctrl = ctrl.csr_read(BANK_SHELL, SHELL_REG_CTRL)
        assert (shell_ctrl & 0x3) == int(RxMode.ADSB_RF_LIVE)
        assert bool((shell_ctrl >> 2) & 1) == prof.ddc_enable
        assert ((shell_ctrl >> 6) & 0x3) == int(prof.ddc_mix_mode)
        assert bool((shell_ctrl >> 16) & 1) == prof.pre_dc_en

    # Verify reconnect preserves toggle state without losing a transaction
    ctrl2 = AdsbBladeRfController(backend)
    assert ctrl2.csr_read(BANK_SHELL, SHELL_REG_ID) == SHELL_ID_MAGIC

    # Verify bad ID raises BladeRfError (using the active controller handle)
    backend.shell_regs[SHELL_REG_ID] = 0x12345678
    with pytest.raises(BladeRfError):
        ctrl2.verify_fpga_ids()


def test_sigmf_streamer_ci16_and_cf32_and_daemon_ctl(tmp_path: Path) -> None:
    # Create synthetic cf32_le SigMF recording (1000 samples @ 8 Msps)
    meta = tmp_path / "rec.sigmf-meta"
    data = tmp_path / "rec.sigmf-data"
    meta.write_text(
        json.dumps(
            {
                "global": {"core:datatype": "cf32_le", "core:sample_rate": 8_000_000},
                "captures": [{"core:sample_start": 0, "core:frequency": 1_090_000_000}],
            }
        ),
        encoding="utf-8",
    )
    iq_f = np.zeros((1000, 2), dtype="<f4")
    iq_f[0] = [0.5, -0.5]
    data.write_bytes(iq_f.tobytes())

    info = load_sigmf_metadata(meta)
    assert info.total_samples == 1000
    chunks = list(iter_sigmf_ci16_chunks(info, chunk_samples=512, flush_trailer_samples=2000))
    total_samples = sum(len(c) // 4 for c in chunks)
    assert total_samples >= 3000
    assert total_samples % FX3_SS_BLOCK_WORDS == 0
    first_i, first_q = struct.unpack_from("<hh", chunks[0], 0)
    assert abs(first_i - 16384) <= 1 and abs(first_q + 16384) <= 1

    # End-to-end stream_sigmf_file against mocked backend returning 1 encoded FPGA frame
    backend = MockBladeRfBackend()
    fr = _sample_frame()
    backend.rx_queue.append(pack_fpga_record(RECORD_TYPE_DATA, rec_seq=1, active_mode=2, frame=fr))
    ctrl = AdsbBladeRfController(backend)

    res = stream_sigmf_file(ctrl, meta, flush_trailer_samples=2000)
    assert res.samples_sent == total_samples
    assert res.crc_errors == 0
    assert len(res.frames) == 1 and res.frames[0] == fr

    # Test PersistentReceiverDaemon live JSON control socket (rf -> status -> sigmf -> stop)
    # Emit a decoded frame in response to sync_tx (matching real hardware behavior)
    orig_sync_tx = backend.sync_tx
    emitted_once = {"done": False}

    def _sync_tx_with_rx_reply(samples_bytes: bytes, timeout_ms: int = 5000) -> None:
        orig_sync_tx(samples_bytes, timeout_ms=timeout_ms)
        if not emitted_once["done"]:
            emitted_once["done"] = True
            backend.rx_queue.append(
                pack_fpga_record(RECORD_TYPE_DATA, rec_seq=2, active_mode=2, frame=fr)
            )

    backend.sync_tx = _sync_tx_with_rx_reply  # type: ignore[method-assign]
    sinks = FrameSinkMux(quiet=True)
    daemon = PersistentReceiverDaemon(ctrl, sinks, ctrl_listen="127.0.0.1:0")
    t = threading.Thread(target=daemon.run_forever, daemon=True)
    t.start()
    try:
        for _ in range(40):
            if daemon._ctrl_sock is not None:
                break
            time.sleep(0.02)
        addr = f"127.0.0.1:{daemon.bound_ctrl_port}"
        r_rf = send_control_command(addr, {"cmd": "rf", "lo_profile": "+4m", "gain": 38})
        assert r_rf["ok"] is True and r_rf["lo_profile"] == "+4m"

        r_st = send_control_command(addr, {"cmd": "status"})
        assert r_st["ok"] is True and r_st["status"]["active_mode"] == "ADSB_RF_LIVE"

        r_sig = send_control_command(addr, {"cmd": "sigmf", "meta": str(meta)})
        assert r_sig["ok"] is True and r_sig["frames_decoded"] == 1

        r_stop = send_control_command(addr, {"cmd": "stop"})
        assert r_stop["ok"] is True
        t.join(timeout=2.0)
    finally:
        sinks.close()


def test_check_quartus_reports_parser_pass_and_fail(tmp_path: Path) -> None:
    (tmp_path / "adsb_more1090x115.fit.summary").write_text(
        """Fitter Status : Successful
Device : EP4CE115F23C8
Total logic elements : 38,420 / 114,480 ( 34 % )
Total registers : 24,100
Total memory bits : 1,850,000 / 3,981,312 ( 46 % )
Embedded Multiplier 9-bit elements : 72 / 532 ( 14 % )
Total PLLs : 3 / 4 ( 75 % )
""",
        encoding="utf-8",
    )
    (tmp_path / "adsb_more1090x115.fit.rpt").write_text(
        "; M9Ks                                ; 238 / 432 ( 55 % ) ;\n",
        encoding="utf-8",
    )
    (tmp_path / "adsb_more1090x115.sta.rpt").write_text(
        """; Slow 1200mV 85C Model Fmax Summary ;
+------------+-----------------+------------------------------------------------------------+
; Fmax       ; Restricted Fmax ; Clock Name                                                 ;
+------------+-----------------+------------------------------------------------------------+
; 133.45 MHz ; 133.45 MHz      ; U_adsb_pll|altpll_component|auto_generated|pll1|clk[0]     ;
+------------+-----------------+------------------------------------------------------------+
; Slow 1200mV 85C Model Setup Summary ;
+--------------------------------------------------------+--------+-------+
; Clock                                                  ; Slack  ; TNS   ;
+--------------------------------------------------------+--------+-------+
; U_adsb_pll|altpll_component|auto_generated|pll1|clk[0] ; 0.312  ; 0.000 ;
+--------------------------------------------------------+--------+-------+
; Fast 1200mV 0C Model Hold Summary ;
+--------------------------------------------------------+--------+-------+
; Clock                                                  ; Slack  ; TNS   ;
+--------------------------------------------------------+--------+-------+
; U_adsb_pll|altpll_component|auto_generated|pll1|clk[0] ; 0.145  ; 0.000 ;
+--------------------------------------------------------+--------+-------+
""",
        encoding="utf-8",
    )
    (tmp_path / "adsb_more1090x115.rbf").write_bytes(b"\xFF" * 1_500_000)

    metrics = collect_metrics(tmp_path)
    assert metrics.total_logic_elements == 38420
    assert metrics.m9k_blocks == 238
    assert metrics.dsp_9bit_elements == 72
    assert metrics.total_plls == 3
    assert metrics.adsb_aclk_fmax_mhz == pytest.approx(133.45)
    assert metrics.adsb_hold_slack_ns == pytest.approx(0.145)
    assert evaluate_gates(metrics, QuartusGateThresholds()) == []

    # Verify timing gate catches sub-128 MHz regression
    fails = evaluate_gates(metrics, QuartusGateThresholds(min_adsb_fmax_mhz=140.0))
    assert any("Fmax" in f for f in fails)
