"""Unit tests for bladeRF x115 host protocol, Beast/AVR TCP, CSR mailbox, SigMF streamer, and Quartus checker."""

from __future__ import annotations

import csv
import gzip
import hashlib
import json
import socket
import struct
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from fpga.boards.bladerf_x115.check_quartus_reports import (
    QuartusGateThresholds,
    collect_metrics,
    evaluate_gates,
)
from sw.bladerf_adsb.cli import (
    CSV_COLUMNS,
    FrameSinkMux,
    PersistentReceiverDaemon,
    build_parser,
    run_hardware_selftest,
    send_control_command,
)
from sw.bladerf_adsb.device import (
    ADSB_CORE_BUILD_ID,
    BANK_CORE,
    BANK_SHELL,
    BITSTREAM_ENV_VAR,
    BLADERF_CHANNEL_RX0,
    BLADERF_RX_X1,
    CORE_REG_BAND_CFG,
    CORE_REG_BUILD_ID,
    CORE_REG_CTRL,
    CORE_REG_LO_OFFSET_Q1_31,
    MAILBOX_MAGIC_BYTE,
    RX_STREAM_TIMEOUT_MS,
    SHELL_ID_MAGIC,
    SHELL_REG_CNT_SIGMF_SAMPLES,
    SHELL_REG_CTRL,
    SHELL_REG_HB_PERIOD,
    SHELL_REG_ID,
    SHELL_REG_SIGMF_PACE,
    SHELL_REG_STATUS,
    AdsbBladeRfController,
    BladeRfError,
    RxMode,
    open_bitstream_file,
    resolve_default_bitstream,
)
from sw.bladerf_adsb.protocol import (
    RECORD_TYPE_DATA,
    RECORD_TYPE_HEARTBEAT,
    AvrTcpServer,
    BeastTcpClient,
    BeastTcpServer,
    FpgaHeartbeatRecord,
    FpgaIqBlockRecord,
    FpgaPacketRecord,
    FpgaStreamParser,
    encode_avr_frame,
    encode_beast_frame,
    pack_fpga_record,
    pack_iq_block_record,
    toa_to_mlat_12mhz,
)
from sw.bladerf_adsb.rf_debug import (
    SigMfIqWriter,
    analyze_iq_samples,
    run_reference_comparison,
    save_rf_diagnostic_plot,
)
from sw.bladerf_adsb.sigmf_streamer import (
    DEFAULT_CHUNK_SAMPLES,
    FX3_SS_BLOCK_WORDS,
    compare_frames_against_jsonl,
    iter_sigmf_ci16_chunks,
    load_sigmf_metadata,
    stream_sigmf_file,
    synthesize_selftest_sigmf,
)
from sw.golden_model.stage6a_framing import DecodedFrame


class MockBladeRfBackend:
    """In-memory mock of libbladeRF + expansion_gpio CSR mailbox for offline testing."""

    def __init__(self) -> None:
        self.opened = False
        self.fpga_configured = True
        self.loaded_rbf: Path | None = None
        self.loaded_bytes: bytes | None = None
        self.load_count = 0
        self.rf_cfg: dict[str, int] = {}
        self.enabled: dict[int, bool] = {}
        self.enable_calls: list[tuple[int, bool]] = []
        self.sync_config_calls: list[tuple[int, int, int, int, int, int]] = []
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
            SHELL_REG_HB_PERIOD: 32_000_000,
            SHELL_REG_STATUS: (1 << 2) | 1,  # active_mode=1, pll_locked=1
            SHELL_REG_CNT_SIGMF_SAMPLES: 0,
        }

    def open(self, device_spec: str | None = None) -> None:
        self.opened = True

    def close(self) -> None:
        self.opened = False

    def is_fpga_configured(self) -> bool:
        return self.fpga_configured

    def load_fpga(self, rbf_path: Path) -> None:
        self.loaded_rbf = rbf_path
        self.loaded_bytes = rbf_path.read_bytes() if rbf_path.is_file() else None
        self.load_count += 1
        self.fpga_configured = True
        self.shell_regs[SHELL_REG_ID] = SHELL_ID_MAGIC
        self.core_regs[CORE_REG_BUILD_ID] = ADSB_CORE_BUILD_ID
        self.shell_regs[SHELL_REG_STATUS] |= 1  # PLL locked
        self._last_toggle = 0
        self.gpio_dir = 0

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
        self.sync_config_calls.append(
            (layout, fmt, num_buffers, buffer_size, num_transfers, stream_timeout_ms)
        )

    def enable_module(self, channel: int, enable: bool) -> None:
        self.enabled[channel] = enable
        self.enable_calls.append((channel, enable))

    def sync_rx(self, num_samples: int, timeout_ms: int = 1000) -> bytes:
        if self.rx_queue:
            return self.rx_queue.pop(0)
        time.sleep(0.01)
        return bytes(num_samples * 4)

    def sync_tx(self, samples_bytes: bytes, timeout_ms: int = 5000) -> None:
        self.tx_chunks.append(samples_bytes)
        self.shell_regs[SHELL_REG_CNT_SIGMF_SAMPLES] = (
            self.shell_regs.get(SHELL_REG_CNT_SIGMF_SAMPLES, 0) + (len(samples_bytes) // 4)
        ) & 0xFFFFFFFF

    def device_info(self) -> dict[str, object]:
        return {
            "backend": "mock",
            "board_name": "mock-bladerf1",
            "serial": "00000000000000000000000000000000",
            "fpga_size_kle": 115,
            "usb_speed": "SUPER_SPEED",
        }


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
    assert res.samples_sent >= total_samples
    assert res.samples_sent % DEFAULT_CHUNK_SAMPLES == 0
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


def test_compare_frames_against_jsonl_and_disable_dc_notch(tmp_path: Path) -> None:
    fr0 = _sample_frame("8d1a1a2299441a00112233445566")
    fr1 = DecodedFrame(
        payload_112=0x8D400AFE990C2FABF0043617AA40,
        err_bits=0,
        df=17,
        icao_hit=True,
        shift_ambig=False,
        iq_ovf=False,
        trig_ovf=False,
        toa_samples_uq48_16=(10_000_000 << 16),  # 1.25 s @ 8 Msps
        freq_norm_q1_31=int(round((-50_000.0 / 8_000_000.0) * (1 << 31))),
        cn0_dbhz_q8_8=int(round(80.0 * 256.0)),
        seq_num=43,
    )
    jsonl_path = tmp_path / "golden.jsonl"
    jsonl_path.write_text(
        "\n".join(json.dumps(f.to_json_dict()) for f in (fr0, fr1)) + "\n",
        encoding="utf-8",
    )

    # Full match (with slight 1/16-sample TOA delta on fr0)
    fr0_hw = DecodedFrame(
        payload_112=fr0.payload_112,
        err_bits=fr0.err_bits,
        df=fr0.df,
        icao_hit=fr0.icao_hit,
        shift_ambig=fr0.shift_ambig,
        iq_ovf=False,
        trig_ovf=False,
        toa_samples_uq48_16=fr0.toa_samples_uq48_16 + 0x1000,  # +1/16 sample = 7.8125 ns
        freq_norm_q1_31=fr0.freq_norm_q1_31,
        cn0_dbhz_q8_8=fr0.cn0_dbhz_q8_8,
        seq_num=0,
    )
    cmp_full = compare_frames_against_jsonl([fr0_hw, fr1], jsonl_path)
    assert cmp_full["matched"] == 2
    assert cmp_full["fpga_only"] == 0
    assert cmp_full["ref_only"] == 0
    assert cmp_full["recall"] == pytest.approx(1.0)
    assert cmp_full["precision"] == pytest.approx(1.0)
    assert cmp_full["pass_99_8pct"] is True
    assert cmp_full["toa_diff_p99_ns"] == pytest.approx(7.734, abs=0.05)
    assert cmp_full["toa_rms_ns"] == pytest.approx(5.524, abs=0.05)

    # max_seconds=1.0 should filter out fr1 (at 1.25 s) from reference
    cmp_1s = compare_frames_against_jsonl([fr0_hw], jsonl_path, max_seconds=1.0)
    assert cmp_1s["ref_frame_count"] == 1
    assert cmp_1s["matched"] == 1
    assert cmp_1s["ref_only"] == 0

    # Verify CLI parser exposes --disable-dc-notch, --compare-jsonl, and selftest
    parser = build_parser()
    ns_sig = parser.parse_args(
        [
            "sigmf",
            "rec.sigmf-meta",
            "--disable-dc-notch",
            "--compare-jsonl",
            str(jsonl_path),
            "--loop",
            "--wait-beast",
        ]
    )
    assert ns_sig.disable_dc_notch is True
    assert ns_sig.compare_jsonl == jsonl_path
    assert ns_sig.loop is True
    assert ns_sig.wait_beast is True
    ns_st = parser.parse_args(["selftest", "--bitstream", "foo.rbf", "--skip-rf"])
    assert ns_st.bitstream == Path("foo.rbf")
    assert ns_st.skip_rf is True

    # Verify stream_sigmf_file passes enable_dc_notch=False into CORE_REG_CTRL bit 1
    meta = tmp_path / "tiny.sigmf-meta"
    data = tmp_path / "tiny.sigmf-data"
    meta.write_text(
        json.dumps(
            {
                "global": {"core:datatype": "ci16_le", "core:sample_rate": 8_000_000},
                "captures": [{"core:sample_start": 0, "core:frequency": 1_090_000_000}],
            }
        ),
        encoding="utf-8",
    )
    data.write_bytes(bytes(1024 * 4))

    backend = MockBladeRfBackend()
    backend.rx_queue.append(pack_fpga_record(RECORD_TYPE_DATA, rec_seq=1, active_mode=2, frame=fr0))
    ctrl = AdsbBladeRfController(backend)
    res = stream_sigmf_file(
        ctrl,
        meta,
        enable_dc_notch=False,
        compare_jsonl=jsonl_path,
        max_seconds=1.0,
        flush_trailer_samples=2048,
    )
    assert (ctrl.csr_read(BANK_CORE, CORE_REG_CTRL) & 0x02) == 0
    assert res.golden_comparison is not None
    assert res.golden_comparison["matched"] == 1


def test_run_hardware_selftest_pass_skip_rf_and_fail(tmp_path: Path) -> None:
    # Precompute expected golden frames for the deterministic 3-burst selftest dataset
    _meta, _specs, golden_frames = synthesize_selftest_sigmf(tmp_path / "synth_check")
    assert len(golden_frames) == 3

    backend = MockBladeRfBackend()
    orig_sync_tx = backend.sync_tx
    sent_once = {"done": False}

    def _mock_fpga_decode_on_tx(samples_bytes: bytes, timeout_ms: int = 5000) -> None:
        orig_sync_tx(samples_bytes, timeout_ms=timeout_ms)
        if not sent_once["done"]:
            sent_once["done"] = True
            pkt_blob = b"".join(
                pack_fpga_record(RECORD_TYPE_DATA, rec_seq=i, active_mode=2, frame=gf)
                for i, gf in enumerate(golden_frames)
            )
            backend.rx_queue.append(pkt_blob)

    backend.sync_tx = _mock_fpga_decode_on_tx  # type: ignore[method-assign]
    ctrl = AdsbBladeRfController(backend)

    # 1. Run with skip_rf=True (Mode 2 HIL focus)
    rbf = tmp_path / "fake.rbf"
    rbf.write_bytes(b"\x00" * 64)
    rep_skip = run_hardware_selftest(ctrl, bitstream=rbf, skip_rf=True)
    assert rep_skip["passed"] is True
    assert backend.loaded_rbf == rbf
    assert rep_skip["stages"]["fpga_ids"]["passed"] is True
    assert rep_skip["stages"]["csr_loopback"]["passed"] is True
    assert rep_skip["stages"]["sigmf_hil"]["passed"] is True
    assert rep_skip["stages"]["sigmf_hil"]["matched_frames"] == 3
    assert rep_skip["stages"]["raw_iq_passthrough"]["passed"] is True
    assert rep_skip["stages"]["live_rf_heartbeat"]["skipped"] is True
    # Confirm CSR loopback restored original HB_PERIOD
    assert ctrl.csr_read(BANK_SHELL, SHELL_REG_HB_PERIOD) == 32_000_000

    # 2. Run with skip_rf=False and inject a heartbeat record during Stage 5
    sent_once["done"] = False
    orig_sync_rx = backend.sync_rx

    def _mock_rx_with_hb(num_samples: int, timeout_ms: int = 1000) -> bytes:
        if (
            not backend.rx_queue
            and ((backend.shell_regs[SHELL_REG_STATUS] >> 2) & 0x3) == int(RxMode.ADSB_RF_LIVE)
        ):
            return pack_fpga_record(RECORD_TYPE_HEARTBEAT, rec_seq=99, active_mode=1)
        return orig_sync_rx(num_samples, timeout_ms=timeout_ms)

    backend.sync_rx = _mock_rx_with_hb  # type: ignore[method-assign]
    rep_full = run_hardware_selftest(ctrl, skip_rf=False)
    assert rep_full["passed"] is True
    assert rep_full["stages"]["live_rf_heartbeat"]["passed"] is True
    assert rep_full["stages"]["live_rf_heartbeat"]["heartbeats_received"] >= 1

    # 3. Verify failure when FPGA returns 0 decoded frames in Stage 3
    backend.sync_tx = orig_sync_tx  # type: ignore[method-assign]
    rep_fail = run_hardware_selftest(ctrl, skip_rf=True)
    assert rep_fail["passed"] is False
    assert rep_fail["stages"]["sigmf_hil"]["passed"] is False


def test_frame_sink_csv_logging_and_cli_args(tmp_path: Path) -> None:
    csv_path = tmp_path / "logs" / "rf_frames.csv"
    fr = _sample_frame()

    sinks1 = FrameSinkMux(csv_path=csv_path, quiet=True)
    try:
        sinks1.emit(fr)
    finally:
        sinks1.close()

    # Re-opening same CSV path must append without duplicating header
    sinks2 = FrameSinkMux(csv_path=csv_path, quiet=True)
    try:
        sinks2.emit(fr)
    finally:
        sinks2.close()

    with csv_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.reader(f))
    assert len(rows) == 3
    assert tuple(rows[0]) == CSV_COLUMNS
    for row in rows[1:]:
        rec = dict(zip(CSV_COLUMNS, row, strict=True))
        assert rec["df"] == "17"
        assert rec["icao"] == fr.icao_hex
        assert rec["err_bits"] == "1"
        assert rec["icao_hit"] == "1"
        assert float(rec["cn0_dbhz"]) == pytest.approx(75.5, abs=1e-3)
        assert float(rec["freq_hz"]) == pytest.approx(12345.0, abs=1.0)
        assert rec["payload"] == fr.payload_hex

    parser = build_parser()
    ns_rf = parser.parse_args(["rf", "--csv", str(csv_path), "--beast-listen", "0.0.0.0:30005"])
    assert ns_rf.csv == csv_path
    ns_run = parser.parse_args(["run", "--csv", str(csv_path), "--rf-lshift", "3"])
    assert ns_run.csv == csv_path
    assert ns_run.rf_lshift == 3


def test_iq_block_protocol_sigmf_writer_rf_stats_plot_and_ref_cmp(tmp_path: Path) -> None:
    # 1. Verify REC_IQ_BLOCK parsing, CRC-32 resync, and interleaving with REC_DATA + REC_HB
    fr = _sample_frame()
    iq_a = np.arange(507 * 2, dtype="<i2").reshape(507, 2)
    iq_b = (np.arange(80 * 2, dtype="<i2") - 50).reshape(80, 2)
    blk_a = pack_iq_block_record(
        iq_a.tobytes(), rec_seq=10, active_mode=1, tap_mode=2, first_sample_cnt=1000
    )
    blk_b = pack_iq_block_record(
        iq_b.tobytes(), rec_seq=11, active_mode=1, tap_mode=2, first_sample_cnt=1507
    )
    bad_blk = bytearray(blk_a)
    bad_blk[32] ^= 0x55
    pkt = pack_fpga_record(RECORD_TYPE_DATA, rec_seq=12, active_mode=1, frame=fr)
    hb = pack_fpga_record(RECORD_TYPE_HEARTBEAT, rec_seq=13, active_mode=1, shell_sample_cnt=2000)

    blob = bytes(bad_blk) + blk_a + pkt + blk_b + hb
    parser = FpgaStreamParser()
    recs = []
    for i in range(0, len(blob), 113):
        recs.extend(parser.feed(blob[i : i + 113]))

    assert parser.crc_errors == 1
    assert parser.iq_blocks_ok == 2
    assert parser.iq_samples_ok == 587
    assert parser.records_ok == 1
    assert parser.heartbeats_ok == 1
    iq_recs = [r for r in recs if isinstance(r, FpgaIqBlockRecord)]
    assert len(iq_recs) == 2
    assert iq_recs[0].first_sample_cnt == 1000 and iq_recs[0].tap_mode == 2
    assert np.array_equal(np.frombuffer(iq_recs[0].samples_bytes, dtype="<i2").reshape(-1, 2), iq_a)
    assert np.array_equal(np.frombuffer(iq_recs[1].samples_bytes, dtype="<i2").reshape(-1, 2), iq_b)

    # 2. Verify SigMfIqWriter writes valid SigMF and tracks sample gaps
    writer = SigMfIqWriter(tmp_path / "rec_test")
    writer.write_block(iq_recs[0])
    # Inject a gap of 100 samples
    gapped = FpgaIqBlockRecord(
        rec_seq=14,
        active_mode=1,
        tap_mode=1,
        shell_flags=3,
        first_sample_cnt=1607,
        num_samples=80,
        samples_bytes=iq_b.tobytes(),
    )
    writer.write_block(gapped)
    info = writer.close()
    assert info["total_samples"] == 587
    assert info["gap_count"] == 1
    assert info["total_dropped_samples"] == 100
    assert info["capped"] is False
    assert Path(info["meta_path"]).is_file() and Path(info["data_path"]).is_file()

    # 2b. Verify max_bytes safety cap cleanly truncates, closes .sigmf-meta, and returns False
    capped_writer = SigMfIqWriter(tmp_path / "rec_capped", max_bytes=400)
    assert capped_writer.write_block(iq_recs[0]) is False
    assert capped_writer.write_block(iq_recs[1]) is False
    cap_info = capped_writer.close()
    assert cap_info["capped"] is True
    assert cap_info["bytes_written"] == 400
    assert cap_info["total_samples"] == 100
    assert Path(cap_info["data_path"]).stat().st_size == 400

    # 3. Verify analyze_iq_samples, 4-panel PNG plot, and FPGA-vs-reference comparison on synthetic DF17
    meta_path, _specs, golden_frames = synthesize_selftest_sigmf(tmp_path / "synth_rf")
    assert len(golden_frames) == 3
    iq_synth = np.fromfile(meta_path.with_suffix(".sigmf-data"), dtype="<i2").reshape(-1, 2)
    stats = analyze_iq_samples(iq_synth, fs_hz=8_000_000.0)
    assert stats["num_samples"] == len(iq_synth)
    assert stats["burst_candidates_10db"] >= 3
    assert stats["clip_samples"] == 0

    png_path = save_rf_diagnostic_plot(
        iq_synth, 8_000_000.0, tmp_path / "diag.png", stats, fpga_frames=golden_frames
    )
    assert png_path.is_file() and png_path.stat().st_size > 10_000

    # Shift FPGA frame TOAs by an arbitrary first_sample_cnt=50000 to verify exact rebasing
    offset_scnt = 50_000
    shifted_fpga = [
        DecodedFrame(
            payload_112=f.payload_112,
            err_bits=f.err_bits,
            df=f.df,
            icao_hit=f.icao_hit,
            shift_ambig=f.shift_ambig,
            iq_ovf=f.iq_ovf,
            trig_ovf=f.trig_ovf,
            toa_samples_uq48_16=f.toa_samples_uq48_16 + (offset_scnt << 16),
            freq_norm_q1_31=f.freq_norm_q1_31,
            cn0_dbhz_q8_8=f.cn0_dbhz_q8_8,
            seq_num=f.seq_num,
        )
        for f in golden_frames
    ]
    cmp = run_reference_comparison(
        meta_path,
        shifted_fpga,
        first_sample_cnt=offset_scnt,
        enable_dc_notch=False,
        include_float_ref=True,
        include_more1090=False,
    )
    assert cmp["python_golden"]["matched"] == 3
    assert cmp["python_golden"]["toa_rms_ns"] == pytest.approx(0.0, abs=0.01)
    assert cmp["float_reference"]["matched"] == 3

    # 4. Verify CLI parser for rf-verify, --record-sigmf, and ctl snapshot
    parser_cli = build_parser()
    ns_rv = parser_cli.parse_args(
        [
            "rf-verify",
            "--lo-profile",
            "+4m",
            "--gain",
            "58",
            "--tap-mode",
            "continuous",
            "--seconds",
            "3.5",
            "--record-sigmf",
            str(tmp_path / "cap"),
            "--plot",
            str(tmp_path / "p.png"),
        ]
    )
    assert ns_rv.lo_profile == "+4m" and ns_rv.gain == 58 and ns_rv.tap_mode == "continuous"
    assert ns_rv.record_sigmf == tmp_path / "cap" and ns_rv.plot == tmp_path / "p.png"
    ns_snap = parser_cli.parse_args(["ctl", "snapshot", "--out", str(tmp_path / "s"), "--run-ref"])
    assert ns_snap.ctl_cmd == "snapshot" and ns_snap.run_ref is True


def test_bundled_bitstream_integrity_and_resolution(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Bundled .rbf.gz checksum, transparent decompression, cleanup, and resolution priority."""
    monkeypatch.delenv(BITSTREAM_ENV_VAR, raising=False)
    missing_local = tmp_path / "nonexistent.rbf"

    # 1. Bundled fallback resolves, decompresses cleanly, matches SHA-256, and cleans up temp file
    sha_file = (
        Path(__file__).resolve().parents[2]
        / "sw"
        / "bladerf_adsb"
        / "bitstreams"
        / "adsb_more1090x115.rbf.sha256sum"
    )
    expected_sha = sha_file.read_text(encoding="utf-8").strip().split()[0]

    with resolve_default_bitstream(local_build_path=missing_local) as (resolved, source):
        assert source == "bundled:adsb_more1090x115.rbf.gz"
        assert resolved.is_file()
        with open_bitstream_file(resolved) as plain_rbf:
            assert plain_rbf.suffix == ".rbf"
            assert plain_rbf != resolved
            actual_sha = hashlib.sha256(plain_rbf.read_bytes()).hexdigest()
            assert actual_sha == expected_sha
        # Temp file must be deleted as soon as open_bitstream_file exits
        assert not plain_rbf.exists()

    # 2. Priority order: explicit > env var > local build > bundled
    local_rbf = tmp_path / "local.rbf"
    local_rbf.write_bytes(b"LOCAL_RBF")
    env_rbf = tmp_path / "env.rbf.gz"
    env_rbf.write_bytes(gzip.compress(b"ENV_RBF"))
    explicit_rbf = tmp_path / "explicit.rbf"
    explicit_rbf.write_bytes(b"EXPLICIT_RBF")

    with resolve_default_bitstream(local_build_path=local_rbf) as (p, src):
        assert p == local_rbf and src == str(local_rbf)

    monkeypatch.setenv(BITSTREAM_ENV_VAR, str(env_rbf))
    with resolve_default_bitstream(local_build_path=local_rbf) as (p, src):
        assert p == env_rbf and BITSTREAM_ENV_VAR in src
        with open_bitstream_file(p) as plain:
            assert plain.read_bytes() == b"ENV_RBF"

    with resolve_default_bitstream(explicit_rbf, local_build_path=local_rbf) as (p, src):
        assert p == explicit_rbf and src == str(explicit_rbf)


def test_ensure_fpga_loaded_and_cli_bitstream_flags(tmp_path: Path) -> None:
    """Auto-load skips when ADS-B FPGA is ready and programs when unconfigured or mismatched."""
    rbf_gz = tmp_path / "test_adsb.rbf.gz"
    rbf_gz.write_bytes(gzip.compress(b"MOCK_RBF_IMAGE"))

    # 1. Already configured with matching IDs + PLL lock -> skip reload
    backend = MockBladeRfBackend()
    ctrl = AdsbBladeRfController(backend)
    info = ctrl.ensure_fpga_loaded(bitstream=rbf_gz)
    assert info["loaded"] is False
    assert info["bitstream"] is None
    assert backend.load_count == 0

    # 2. force_reload=True -> loads even when already configured
    info_force = ctrl.ensure_fpga_loaded(bitstream=rbf_gz, force_reload=True)
    assert info_force["loaded"] is True
    assert backend.load_count == 1
    assert backend.loaded_bytes == b"MOCK_RBF_IMAGE"

    # 3. Unconfigured FPGA -> auto-loads when enabled, fails when auto_load=False
    backend.fpga_configured = False
    with pytest.raises(BladeRfError, match="not configured"):
        ctrl.ensure_fpga_loaded(bitstream=rbf_gz, auto_load=False)
    assert backend.load_count == 1

    info_cold = ctrl.ensure_fpga_loaded(bitstream=rbf_gz, auto_load=True)
    assert info_cold["loaded"] is True
    assert info_cold["pll_locked"] is True
    assert backend.load_count == 2

    # 4. Wrong bitstream loaded (e.g. stock hostedx115.rbf) -> auto-reloads
    backend.shell_regs[SHELL_REG_ID] = 0xDEADBEEF
    with pytest.raises(BladeRfError, match="Unexpected SHELL_ID"):
        ctrl.ensure_fpga_loaded(bitstream=rbf_gz, auto_load=False)
    info_mismatch = ctrl.ensure_fpga_loaded(bitstream=rbf_gz, auto_load=True)
    assert info_mismatch["loaded"] is True
    assert backend.load_count == 3

    # 5. PLL unlocked -> auto-reloads
    backend.shell_regs[SHELL_REG_STATUS] &= ~1
    info_pll = ctrl.ensure_fpga_loaded(bitstream=rbf_gz, auto_load=True)
    assert info_pll["loaded"] is True
    assert info_pll["pll_locked"] is True
    assert backend.load_count == 4

    # 6. CLI parser exposes optional load arg & bitstream flags across streaming subcommands
    parser = build_parser()
    assert parser.parse_args(["load"]).bitstream is None
    assert parser.parse_args(["load", str(rbf_gz)]).bitstream == rbf_gz
    for cmd in (["run"], ["rf"], ["rf-verify"], ["sigmf", "x.sigmf-meta"], ["selftest"]):
        ns = parser.parse_args([*cmd, "--bitstream", str(rbf_gz), "--reload-fpga", "--no-auto-load"])
        assert ns.bitstream == rbf_gz
        assert ns.reload_fpga is True
        assert ns.no_auto_load is True


def test_rx_stream_timeout_and_daemon_auto_recovery() -> None:
    """RX sync_config must exceed num_xfers * hb_period and daemon must auto-recover dead streams."""
    assert RX_STREAM_TIMEOUT_MS >= 5_000

    backend = MockBladeRfBackend()
    ctrl = AdsbBladeRfController(backend)
    sinks = FrameSinkMux(quiet=True)
    fr_after = _sample_frame()

    # Simulate a libbladeRF RX stream that dies after a timeout until RX0 is reconfigured
    stream_state = {"dead": False, "inject_after_recover": False}
    orig_sync_rx = backend.sync_rx
    orig_enable = backend.enable_module

    def _enable_with_sys_rst(channel: int, enable: bool) -> None:
        orig_enable(channel, enable)
        if channel == BLADERF_CHANNEL_RX0 and enable:
            # Simulate FX3 alt-setting sys_rst resetting RF/shell CSRs on RX enable
            backend.rf_cfg["gain_db"] = 0
            if stream_state["dead"]:
                stream_state["dead"] = False
                stream_state["inject_after_recover"] = True

    def _sync_rx_flaky(num_samples: int, timeout_ms: int = 1000) -> bytes:
        if stream_state["dead"]:
            time.sleep(0.005)
            raise BladeRfError("bladerf_sync_rx failed: Operation timed out")
        if stream_state["inject_after_recover"]:
            stream_state["inject_after_recover"] = False
            return pack_fpga_record(RECORD_TYPE_DATA, rec_seq=77, active_mode=1, frame=fr_after)
        return orig_sync_rx(num_samples, timeout_ms=timeout_ms)

    backend.enable_module = _enable_with_sys_rst  # type: ignore[method-assign]
    backend.sync_rx = _sync_rx_flaky  # type: ignore[method-assign]

    daemon = PersistentReceiverDaemon(
        ctrl,
        sinks,
        ctrl_listen="127.0.0.1:0",
        on_rx_enabled=lambda: ctrl.configure_rf_profile("+4m", gain_db=60, rf_lshift=4),
        rx_recover_after_errors=3,
    )
    t = threading.Thread(target=daemon.run_forever, daemon=True)
    t.start()
    try:
        for _ in range(40):
            if daemon._ctrl_sock is not None:
                break
            time.sleep(0.02)
        addr = f"127.0.0.1:{daemon.bound_ctrl_port}"

        # Verify initial sync_config used safe RX_STREAM_TIMEOUT_MS
        rx_cfgs = [c for c in backend.sync_config_calls if c[0] == BLADERF_RX_X1]
        assert len(rx_cfgs) >= 1
        assert rx_cfgs[0][5] == RX_STREAM_TIMEOUT_MS

        # Change live RF gain via ctl rf; recovery must preserve gain=55 (not initial 60)
        r_rf = send_control_command(addr, {"cmd": "rf", "lo_profile": "+4m", "gain": 55})
        assert r_rf["ok"] is True

        # Kill the simulated libbladeRF RX stream and wait for auto-recovery + resumed frame
        stream_state["dead"] = True
        recovered = False
        for _ in range(80):
            r_st = send_control_command(addr, {"cmd": "status"})
            st = r_st["status"]
            if st["rx_stream_recoveries"] >= 1 and st["host_frames"] >= 1:
                recovered = True
                break
            time.sleep(0.025)

        assert recovered is True
        assert st["rx_stream_recoveries"] == 1
        assert st["rx_consecutive_errors"] == 0
        assert st["host_frames"] == 1
        assert "timed out" in (st["last_rx_error"] or "")
        # Active ctl rf profile (gain=55) must have been re-applied after RX0 restart
        assert backend.rf_cfg["gain_db"] == 55
        # Verify disable -> sync_config -> enable sequence occurred during recovery
        assert len([c for c in backend.sync_config_calls if c[0] == BLADERF_RX_X1]) >= 2
        assert (BLADERF_CHANNEL_RX0, False) in backend.enable_calls

        r_stop = send_control_command(addr, {"cmd": "stop"})
        assert r_stop["ok"] is True
        t.join(timeout=2.0)
    finally:
        sinks.close()
