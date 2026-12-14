"""Multi-clock cocotb 2.x + Verilator full-shell testbench for adsb_bladerf_x115_shell.

Drives 4 independent asynchronous clocks:
  - aclk       = 128.0 MHz (7812 ps)
  - fx3_pclk   = 100.0 MHz (10000 ps)
  - nios_clk   =  80.0 MHz (12500 ps)
  - lms_rx_clk =  32.0 MHz (31250 ps, in_valid every 2nd cycle = 16 Msps)
"""

from __future__ import annotations

import struct
from collections import deque

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge
from scipy.signal import resample_poly

from host.bladerf_adsb.device import (
    ADSB_CORE_BUILD_ID,
    BANK_CORE,
    BANK_SHELL,
    CORE_REG_BAND_CFG,
    CORE_REG_BUILD_ID,
    CORE_REG_CTRL,
    CORE_REG_DET_CFG,
    CORE_REG_LO_OFFSET_Q1_31,
    MAILBOX_MAGIC_BYTE,
    SHELL_ID_MAGIC,
    SHELL_REG_CNT_IQ_BLK_SENT,
    SHELL_REG_CNT_IQ_DROP,
    SHELL_REG_CNT_PKT_SENT,
    SHELL_REG_CNT_RF_OVF,
    SHELL_REG_CNT_SIGMF_SAMPLES,
    SHELL_REG_CTRL,
    SHELL_REG_FLUSH_CFG,
    SHELL_REG_HB_PERIOD,
    SHELL_REG_ID,
    SHELL_REG_SIGMF_PACE,
    SHELL_REG_STATUS,
)
from host.bladerf_adsb.protocol import FpgaIqBlockRecord, FpgaPacketRecord, FpgaStreamParser
from sim.golden_model.config import ModelConfig, RuntimeCsr
from sim.golden_model.pipeline import AdsbRxGoldenModel
from sim.golden_model.synth import (
    BurstSpec,
    generate_awgn,
    make_valid_df17_payload,
    synthesize_modes_burst,
)


class ShellHarness:
    """Helper driving multi-clock resets, xb_gpio CSR mailbox, FX3 TX/RX FIFOs, and LMS RX."""

    def __init__(self, dut) -> None:
        self.dut = dut
        self._toggle = 0
        self.tx_queue: deque[int] = deque()
        self.rx_words: list[int] = []
        self._fx3_running = False

    async def start_clocks_and_reset(self) -> None:
        dut = self.dut
        cocotb.start_soon(Clock(dut.aclk, 7812, unit="ps").start())
        cocotb.start_soon(Clock(dut.fx3_pclk, 10000, unit="ps").start())
        cocotb.start_soon(Clock(dut.nios_clk, 12500, unit="ps").start())
        cocotb.start_soon(Clock(dut.lms_rx_clk, 31250, unit="ps").start())

        dut.adsb_pll_locked.value = 0
        dut.nios_reset.value = 1
        dut.xb_gpio_dir.value = 0
        dut.xb_gpio_out.value = 0
        dut.lms_rx_reset.value = 1
        dut.lms_rx_i.value = 0
        dut.lms_rx_q.value = 0
        dut.lms_rx_valid.value = 0
        dut.fx3_reset.value = 1
        dut.fx3_usb_speed_hs.value = 0
        dut.fx3_rx_en.value = 0
        dut.fx3_tx_en.value = 0
        dut.tx_fifo_rdata.value = 0
        dut.tx_fifo_empty.value = 1
        dut.rx_fifo_full.value = 0

        await ClockCycles(dut.lms_rx_clk, 6)
        dut.adsb_pll_locked.value = 1
        dut.nios_reset.value = 0
        dut.lms_rx_reset.value = 0
        dut.fx3_reset.value = 0
        await ClockCycles(dut.aclk, 24)

    async def csr_write(self, bank: int, addr: int, val: int) -> None:
        self._toggle ^= 1
        cmd = (
            (MAILBOX_MAGIC_BYTE << 24)
            | (1 << 23)
            | (self._toggle << 22)
            | ((bank & 0xFF) << 8)
            | (addr & 0xFC)
        )
        self.dut.xb_gpio_out.value = val & 0xFFFFFFFF
        await RisingEdge(self.dut.nios_clk)
        self.dut.xb_gpio_dir.value = cmd
        # Allow CDC + AXI4-Lite completion (~16 nios cycles << 1 us)
        await ClockCycles(self.dut.nios_clk, 20)

    async def csr_read(self, bank: int, addr: int) -> int:
        self._toggle ^= 1
        cmd = (
            (MAILBOX_MAGIC_BYTE << 24)
            | (0 << 23)
            | (self._toggle << 22)
            | ((bank & 0xFF) << 8)
            | (addr & 0xFC)
        )
        self.dut.xb_gpio_dir.value = cmd
        await ClockCycles(self.dut.nios_clk, 24)
        return int(self.dut.xb_gpio_in.value) & 0xFFFFFFFF

    async def wait_mode_switch_done(self) -> None:
        for _ in range(40):
            st = await self.csr_read(BANK_SHELL, SHELL_REG_STATUS)
            if ((st >> 1) & 1) == 0:
                return
            await ClockCycles(self.dut.aclk, 32)
        raise AssertionError("Timed out waiting for mode_switching to clear")

    def start_fx3_bfm(self) -> None:
        if self._fx3_running:
            return
        self._fx3_running = True
        cocotb.start_soon(self._fx3_rx_monitor())
        cocotb.start_soon(self._fx3_tx_driver())

    async def _fx3_rx_monitor(self) -> None:
        dut = self.dut
        while True:
            await RisingEdge(dut.fx3_pclk)
            if int(dut.rx_fifo_wrreq.value):
                self.rx_words.append(int(dut.rx_fifo_wdata.value) & 0xFFFFFFFF)

    async def _fx3_tx_driver(self) -> None:
        """Models Nuand tx_fifo with LPM_SHOWAHEAD = ON."""
        dut = self.dut
        while True:
            if self.tx_queue:
                dut.tx_fifo_empty.value = 0
                dut.tx_fifo_rdata.value = self.tx_queue[0]
            else:
                dut.tx_fifo_empty.value = 1
                dut.tx_fifo_rdata.value = 0
            await RisingEdge(dut.fx3_pclk)
            if int(dut.tx_fifo_rdreq.value) and self.tx_queue:
                self.tx_queue.popleft()

    def pop_rx_bytes(self) -> bytes:
        if not self.rx_words:
            return b""
        data = struct.pack(f"<{len(self.rx_words)}I", *self.rx_words)
        self.rx_words.clear()
        return data

    async def drive_lms_samples(self, iq_12b: np.ndarray, stride_clks: int = 2) -> None:
        """Drive signed 12-bit I/Q samples into lms_rx_i/q on lms_rx_clk."""
        dut = self.dut
        for i_s, q_s in iq_12b:
            dut.lms_rx_i.value = int(i_s) & 0xFFF
            dut.lms_rx_q.value = int(q_s) & 0xFFF
            dut.lms_rx_valid.value = 1
            await RisingEdge(dut.lms_rx_clk)
            if stride_clks > 1:
                dut.lms_rx_valid.value = 0
                await ClockCycles(dut.lms_rx_clk, stride_clks - 1)
        dut.lms_rx_valid.value = 0


def _synth_16msps_burst(
    payload_112: int,
    freq_offset_hz: float,
    dc_i: float = 0.0,
    dc_q: float = 0.0,
    mirror_freq_hz: float | None = None,
    mirror_amp: float = 0.0,
    seed: int = 101,
) -> np.ndarray:
    """Synthesize a 16 Msps 12-bit signed LMS6002D IQ stream with a DF17 burst."""
    rng = np.random.default_rng(seed)
    fs_16m = 16_000_000.0
    n_8m = 6_000  # 0.75 ms @ 8 Msps -> 12,000 samples @ 16 Msps
    burst_bb_8m = synthesize_modes_burst(
        BurstSpec(
            payload_112=payload_112,
            toa_payload_samples=2000.0,
            freq_hz=0.0,
            cn0_avg_dbhz=80.0,
            phase_rad=0.4,
            amplitude_override=0.28,
        ),
        n_samples=n_8m,
        fs_hz=8_000_000.0,
    )
    burst_bb_16m = resample_poly(burst_bb_8m.real, 2, 1) + 1j * resample_poly(burst_bb_8m.imag, 2, 1)
    n_total = len(burst_bb_16m)
    n = np.arange(n_total, dtype=np.float64)
    burst_16m = burst_bb_16m * np.exp(1j * 2.0 * np.pi * (freq_offset_hz / fs_16m) * n)
    noise = generate_awgn(rng, n_total, noise_dbfs=-50.0)
    sig = noise + burst_16m + complex(dc_i, dc_q)
    if mirror_freq_hz is not None and mirror_amp > 0.0:
        sig = sig + mirror_amp * np.exp(1j * 2.0 * np.pi * (mirror_freq_hz / fs_16m) * n)

    i_12 = np.clip(np.rint(sig.real * 2047.0), -2047, 2047).astype(np.int16)
    q_12 = np.clip(np.rint(sig.imag * 2047.0), -2047, 2047).astype(np.int16)
    return np.column_stack((i_12, q_12))


def _synth_8msps_iq16(payload_112: int, freq_offset_hz: float, seed: int = 202) -> np.ndarray:
    rng = np.random.default_rng(seed)
    n_total = 6_000
    sig = generate_awgn(rng, n_total, noise_dbfs=-50.0) + synthesize_modes_burst(
        BurstSpec(
            payload_112=payload_112,
            toa_payload_samples=1600.0,
            freq_hz=freq_offset_hz,
            cn0_avg_dbhz=80.0,
            phase_rad=0.7,
            amplitude_override=0.30,
        ),
        n_samples=n_total,
        fs_hz=8_000_000.0,
    )
    i16 = np.clip(np.rint(sig.real * 32767.0), -32767, 32767).astype(np.int16)
    q16 = np.clip(np.rint(sig.imag * 32767.0), -32767, 32767).astype(np.int16)
    return np.column_stack((i16, q16))


@cocotb.test()
async def test_1_csr_mailbox(dut) -> None:
    """Verify 80 MHz <-> 128 MHz expansion_gpio CSR mailbox for both Shell and AdsbRxCore."""
    h = ShellHarness(dut)
    await h.start_clocks_and_reset()

    shell_id = await h.csr_read(BANK_SHELL, SHELL_REG_ID)
    core_id = await h.csr_read(BANK_CORE, CORE_REG_BUILD_ID)
    assert shell_id == SHELL_ID_MAGIC, f"SHELL_ID mismatch: 0x{shell_id:08X}"
    assert core_id == ADSB_CORE_BUILD_ID, f"BUILD_ID mismatch: 0x{core_id:08X}"

    # Write & read back Shell CSRs
    await h.csr_write(BANK_SHELL, SHELL_REG_SIGMF_PACE, 20)
    assert await h.csr_read(BANK_SHELL, SHELL_REG_SIGMF_PACE) == 20
    await h.csr_write(BANK_SHELL, SHELL_REG_FLUSH_CFG, 128)
    assert await h.csr_read(BANK_SHELL, SHELL_REG_FLUSH_CFG) == 128

    # Write & read back AdsbRxCore AXI4-Lite CSRs (LO_OFFSET_BIN + DET_CFG)
    band_val = (2 << 24) | (246 << 12) | (112 & 0xFFF)
    await h.csr_write(BANK_CORE, CORE_REG_BAND_CFG, band_val)
    assert await h.csr_read(BANK_CORE, CORE_REG_BAND_CFG) == band_val

    det_val = (1440 << 16) | 3000
    await h.csr_write(BANK_CORE, CORE_REG_DET_CFG, det_val)
    assert await h.csr_read(BANK_CORE, CORE_REG_DET_CFG) == det_val


@cocotb.test()
async def test_2_rf_16m_ddc_zero_and_plus_fs4(dut) -> None:
    """Verify Live RF 16->8 Msps HB DDC in both +500k (0 Hz mix) and +4m (+fs/4 + pre-DC + mirror)."""
    h = ShellHarness(dut)
    await h.start_clocks_and_reset()
    h.start_fx3_bfm()
    dut.fx3_rx_en.value = 1

    # Shorten idle flush timeout for fast sim (64 cycles) and disable periodic heartbeat
    await h.csr_write(BANK_SHELL, SHELL_REG_FLUSH_CFG, 64)
    await h.csr_write(BANK_SHELL, SHELL_REG_HB_PERIOD, 0)

    # --- Subtest 2a: +500k profile (16 Msps, 2x HB DDC, 0 Hz mix, signal at -500 kHz) ---
    payload_a = make_valid_df17_payload(np.random.default_rng(11), icao=0x3C6444)
    lo_bin_500k = round(500_000.0 / (8_000_000.0 / 1792.0)) & 0xFFF
    lo_q1_500k = round((500_000.0 / 8_000_000.0) * (1 << 31)) & 0xFFFFFFFF
    await h.csr_write(BANK_CORE, CORE_REG_BAND_CFG, (2 << 24) | (246 << 12) | lo_bin_500k)
    await h.csr_write(BANK_CORE, CORE_REG_LO_OFFSET_Q1_31, lo_q1_500k)
    # SHELL_CTRL: mode=1 (RF), ddc_en=1, hb_en=0, mode_rst=1, mix=00, rf_lshift=4
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (4 << 8) | (1 << 5) | (1 << 2) | 1)
    await h.wait_mode_switch_done()

    iq_a = _synth_16msps_burst(payload_a, freq_offset_hz=-500_000.0, seed=11)
    await h.drive_lms_samples(iq_a, stride_clks=2)
    await ClockCycles(dut.aclk, 4000)

    raw_a = h.pop_rx_bytes()
    assert len(raw_a) % (2048 * 4) == 0 and len(raw_a) >= 2048 * 4, (
        f"Expected flushed 2048-word FX3 SS DMA block(s), got {len(raw_a)//4} words"
    )
    parser = FpgaStreamParser()
    recs_a = [r for r in parser.feed(raw_a) if isinstance(r, FpgaPacketRecord)]
    assert parser.crc_errors == 0
    assert any(r.frame.payload_112 == payload_a for r in recs_a), (
        f"Expected payload {payload_a:028x} in +500k RF mode, got {[r.frame.payload_hex for r in recs_a]}"
    )

    # --- Subtest 2b: +4m profile (16 Msps, +fs/4 mix, pre_dc_en=1, DC spike + strong +4 MHz mirror) ---
    payload_b = make_valid_df17_payload(np.random.default_rng(22), icao=0x4CA7B2)
    # Core DC blocker + notch OFF, lo_offset = 0
    await h.csr_write(BANK_CORE, CORE_REG_CTRL, 0x7C)  # bits [6:2]=1, bits [1:0]=0
    await h.csr_write(BANK_CORE, CORE_REG_BAND_CFG, (2 << 24) | (246 << 12) | 0)
    await h.csr_write(BANK_CORE, CORE_REG_LO_OFFSET_Q1_31, 0)
    # SHELL_CTRL: mode=1, ddc_en=1, mode_rst=1, mix=01 (+fs/4), rf_lshift=4, pre_dc_en=1
    await h.csr_write(
        BANK_SHELL, SHELL_REG_CTRL, (1 << 16) | (4 << 8) | (1 << 6) | (1 << 5) | (1 << 2) | 1
    )
    await h.wait_mode_switch_done()

    # Feed 4000 quiet DC-offset samples first so pre_dc_en converges, then burst at -4.0 MHz + mirror at +4.0 MHz
    iq_b = _synth_16msps_burst(
        payload_b,
        freq_offset_hz=-4_000_000.0,
        dc_i=0.12,
        dc_q=-0.10,
        mirror_freq_hz=+4_000_000.0,
        mirror_amp=0.30,
        seed=22,
    )
    await h.drive_lms_samples(iq_b, stride_clks=2)
    await ClockCycles(dut.aclk, 4000)

    raw_b = h.pop_rx_bytes()
    assert len(raw_b) % (2048 * 4) == 0 and len(raw_b) >= 2048 * 4
    recs_b = [r for r in parser.feed(raw_b) if isinstance(r, FpgaPacketRecord)]
    assert parser.crc_errors == 0
    assert any(r.frame.payload_112 == payload_b for r in recs_b), (
        f"Expected payload {payload_b:028x} in +4m RF mode, got {[r.frame.payload_hex for r in recs_b]}"
    )
    assert await h.csr_read(BANK_SHELL, SHELL_REG_CNT_RF_OVF) == 0


@cocotb.test()
async def test_3_rf_direct_8m_bypass(dut) -> None:
    """Verify Live RF direct 8 Msps mode (ddc_enable=0)."""
    h = ShellHarness(dut)
    await h.start_clocks_and_reset()
    h.start_fx3_bfm()
    dut.fx3_rx_en.value = 1

    await h.csr_write(BANK_SHELL, SHELL_REG_FLUSH_CFG, 64)
    await h.csr_write(BANK_SHELL, SHELL_REG_HB_PERIOD, 0)
    # mode=1, ddc_en=0, rf_lshift=4, mode_rst=1
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (4 << 8) | (1 << 5) | 1)
    await h.wait_mode_switch_done()

    payload = make_valid_df17_payload(np.random.default_rng(33), icao=0xA1B2C3)
    iq16 = _synth_8msps_iq16(payload, freq_offset_hz=35_000.0, seed=33)
    iq12 = np.right_shift(iq16, 4).astype(np.int16)
    await h.drive_lms_samples(iq12, stride_clks=4)  # 32 MHz / 4 = 8 Msps
    await ClockCycles(dut.aclk, 4000)

    raw = h.pop_rx_bytes()
    parser = FpgaStreamParser()
    recs = [r for r in parser.feed(raw) if isinstance(r, FpgaPacketRecord)]
    assert parser.crc_errors == 0
    assert any(r.frame.payload_112 == payload for r in recs)


@cocotb.test()
async def test_4_sigmf_replay_bit_exact_and_mode_switch(dut) -> None:
    """Verify Mode 2 SigMF Replay bit-exactness vs AdsbRxGoldenModel + Mode 0 Raw-IQ switch."""
    h = ShellHarness(dut)
    await h.start_clocks_and_reset()
    h.start_fx3_bfm()
    dut.fx3_rx_en.value = 1
    dut.fx3_tx_en.value = 1

    await h.csr_write(BANK_SHELL, SHELL_REG_FLUSH_CFG, 64)
    await h.csr_write(BANK_SHELL, SHELL_REG_HB_PERIOD, 0)
    await h.csr_write(BANK_SHELL, SHELL_REG_SIGMF_PACE, 16)
    # Preserve custom core reg across mode switch
    await h.csr_write(BANK_CORE, CORE_REG_BAND_CFG, (2 << 24) | (246 << 12) | 0)

    # Switch to Mode 2 (ADSB_SIGMF_REPLAY), sigmf_lshift=0
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (1 << 5) | 2)
    await h.wait_mode_switch_done()

    # Confirm AdsbRxCore CSR preserved across soft-reset RMW
    assert await h.csr_read(BANK_CORE, CORE_REG_BAND_CFG) == ((2 << 24) | (246 << 12) | 0)

    payload = make_valid_df17_payload(np.random.default_rng(44), icao=0x345123)
    iq16 = _synth_8msps_iq16(payload, freq_offset_hz=-120_000.0, seed=44)

    # Golden model reference on the exact same IQ16 vector
    gm = AdsbRxGoldenModel(ModelConfig(csr=RuntimeCsr()))
    golden_frames = gm.process_iq_q15(iq16[:, 0], iq16[:, 1]).frames
    assert len(golden_frames) == 1 and golden_frames[0].payload_112 == payload

    # Stream iq16 into FX3 TX FIFO (32-bit {Q16, I16})
    for i_s, q_s in iq16:
        word = ((int(q_s) & 0xFFFF) << 16) | (int(i_s) & 0xFFFF)
        h.tx_queue.append(word)

    # Wait until all samples are consumed by FX3 BFM AND the 512-deep u_fifo_tx drains at pace_div=16
    for _ in range(400):
        if not h.tx_queue:
            break
        await ClockCycles(dut.aclk, 512)
    assert not h.tx_queue, f"TX FIFO did not drain: {len(h.tx_queue)} samples remaining"
    await ClockCycles(dut.aclk, 12000)

    # Check exact sample count (0 dropped samples!)
    cnt_sigmf = await h.csr_read(BANK_SHELL, SHELL_REG_CNT_SIGMF_SAMPLES)
    assert cnt_sigmf == len(iq16), f"Dropped SigMF samples: got {cnt_sigmf}, expected {len(iq16)}"

    raw = h.pop_rx_bytes()
    parser = FpgaStreamParser()
    recs = [r for r in parser.feed(raw) if isinstance(r, FpgaPacketRecord)]
    assert parser.crc_errors == 0
    assert len(recs) == 1, f"Expected 1 SigMF decoded frame, got {len(recs)}"

    hw_fr = recs[0].frame
    g_fr = golden_frames[0]
    assert hw_fr.payload_112 == g_fr.payload_112
    assert hw_fr.err_bits == g_fr.err_bits
    assert abs(hw_fr.toa_samples_uq48_16 - g_fr.toa_samples_uq48_16) <= 4
    assert hw_fr.freq_norm_q1_31 == g_fr.freq_norm_q1_31
    assert abs(hw_fr.cn0_dbhz_q8_8 - g_fr.cn0_dbhz_q8_8) <= 16
    assert await h.csr_read(BANK_SHELL, SHELL_REG_CNT_PKT_SENT) == 1

    # --- Runtime Switch -> Mode 0 (RAW_IQ_PASSTHROUGH) without hard reset ---
    dut.fx3_tx_en.value = 0
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (1 << 5) | 0)
    await h.wait_mode_switch_done()
    h.pop_rx_bytes()  # Clear any trailing flushed words before raw test

    # Drive known 12-bit signed test vector into LMS RX and verify bit-exact SC16_Q11 output
    test_iq = np.array(
        [
            [123, -456],
            [-2047, 2047],
            [0, -1],
            [512, -512],
            [1023, 777],
            [-128, 64],
        ],
        dtype=np.int16,
    )
    await h.drive_lms_samples(test_iq, stride_clks=2)
    await ClockCycles(dut.fx3_pclk, 80)

    raw_iq_bytes = h.pop_rx_bytes()
    got_iq = np.frombuffer(raw_iq_bytes, dtype="<i2").reshape(-1, 2)
    assert len(got_iq) == len(test_iq), f"Expected {len(test_iq)} raw IQ samples, got {len(got_iq)}"
    assert np.array_equal(got_iq, test_iq), f"Raw IQ mismatch:\ngot={got_iq}\nexp={test_iq}"


@cocotb.test()
async def test_5_iq_tap_continuous_snapshot_and_on_frame(dut) -> None:
    """Verify adsb_iq_tap in TAP_CONTINUOUS, TAP_SNAPSHOT, and TAP_ON_FRAME alongside live decode."""
    h = ShellHarness(dut)
    await h.start_clocks_and_reset()
    h.start_fx3_bfm()
    dut.fx3_rx_en.value = 1
    dut.fx3_tx_en.value = 1

    await h.csr_write(BANK_SHELL, SHELL_REG_FLUSH_CFG, 64)
    await h.csr_write(BANK_SHELL, SHELL_REG_HB_PERIOD, 0)
    await h.csr_write(BANK_SHELL, SHELL_REG_SIGMF_PACE, 16)
    await h.csr_write(BANK_CORE, CORE_REG_BAND_CFG, (2 << 24) | (246 << 12) | 0)

    payload = make_valid_df17_payload(np.random.default_rng(55), icao=0x4ACA0C)
    iq16 = _synth_8msps_iq16(payload, freq_offset_hz=45_000.0, seed=55)

    # --- 1. TAP_CONTINUOUS (mode=1) during Mode 2 SigMF decode ---
    # Switch to Mode 2 with tap_mode=1 ([18:17] = 1)
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (1 << 17) | (1 << 5) | 2)
    await h.wait_mode_switch_done()
    h.pop_rx_bytes()

    for i_s, q_s in iq16:
        h.tx_queue.append(((int(q_s) & 0xFFFF) << 16) | (int(i_s) & 0xFFFF))

    for _ in range(400):
        if not h.tx_queue:
            break
        await ClockCycles(dut.aclk, 512)
    assert not h.tx_queue
    await ClockCycles(dut.aclk, 12000)

    assert await h.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_DROP) == 0
    raw = h.pop_rx_bytes()
    parser = FpgaStreamParser()
    recs = parser.feed(raw)
    assert parser.crc_errors == 0
    pkt_recs = [r for r in recs if isinstance(r, FpgaPacketRecord)]
    iq_recs = [r for r in recs if isinstance(r, FpgaIqBlockRecord)]
    assert len(pkt_recs) == 1 and pkt_recs[0].frame.payload_112 == payload
    expected_blocks = len(iq16) // 507
    assert len(iq_recs) == expected_blocks, f"Expected {expected_blocks} IQ blocks, got {len(iq_recs)}"
    assert await h.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_BLK_SENT) >= expected_blocks

    # Verify exact first_sample_cnt continuity and bit-for-bit sample equality
    captured_chunks = []
    for idx, blk in enumerate(iq_recs):
        assert blk.tap_mode == 1
        assert blk.num_samples == 507
        assert blk.first_sample_cnt == idx * 507
        captured_chunks.append(np.frombuffer(blk.samples_bytes, dtype="<i2").reshape(-1, 2))
    captured_iq = np.vstack(captured_chunks)
    assert np.array_equal(captured_iq, iq16[: expected_blocks * 507])

    # --- 2. TAP_SNAPSHOT (mode=2) CSR-triggered capture ---
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (2 << 17) | (1 << 5) | 2)
    await h.wait_mode_switch_done()
    h.pop_rx_bytes()

    snap_src = iq16[:2500]
    for i_s, q_s in snap_src:
        h.tx_queue.append(((int(q_s) & 0xFFFF) << 16) | (int(i_s) & 0xFFFF))
    for _ in range(250):
        if not h.tx_queue:
            break
        await ClockCycles(dut.aclk, 512)
    # Wait > 512 * 16 = 8192 aclk cycles so u_fifo_tx completely drains into u_iq_tap
    await ClockCycles(dut.aclk, 9500)

    # Trigger snapshot via CSR bit 19 (W1P) while keeping Mode 2 + tap_mode=2
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (1 << 19) | (2 << 17) | 2)
    await ClockCycles(dut.aclk, 16000)

    raw_snap = h.pop_rx_bytes()
    p_snap = FpgaStreamParser()
    snap_recs = [r for r in p_snap.feed(raw_snap) if isinstance(r, FpgaIqBlockRecord)]
    assert p_snap.crc_errors == 0
    snap_iq = np.vstack([np.frombuffer(r.samples_bytes, dtype="<i2").reshape(-1, 2) for r in snap_recs])
    assert len(snap_iq) == len(snap_src), f"Expected {len(snap_src)} snap samples, got {len(snap_iq)}"
    assert snap_recs[0].tap_mode == 2
    assert snap_recs[0].first_sample_cnt == 0
    assert np.array_equal(snap_iq, snap_src)

    # --- 3. TAP_ON_FRAME (mode=3) auto-capture around decoded DF17 burst ---
    await h.csr_write(BANK_SHELL, SHELL_REG_CTRL, (3 << 17) | (1 << 5) | 2)
    await h.wait_mode_switch_done()
    h.pop_rx_bytes()

    for i_s, q_s in iq16:
        h.tx_queue.append(((int(q_s) & 0xFFFF) << 16) | (int(i_s) & 0xFFFF))
    for _ in range(400):
        if not h.tx_queue:
            break
        await ClockCycles(dut.aclk, 512)
    await ClockCycles(dut.aclk, 16000)

    raw_of = h.pop_rx_bytes()
    p_of = FpgaStreamParser()
    of_all = p_of.feed(raw_of)
    assert p_of.crc_errors == 0
    of_pkts = [r for r in of_all if isinstance(r, FpgaPacketRecord)]
    of_iqs = [r for r in of_all if isinstance(r, FpgaIqBlockRecord)]
    assert len(of_pkts) == 1 and of_pkts[0].frame.payload_112 == payload
    assert len(of_iqs) >= 1
    of_samples = np.vstack([np.frombuffer(r.samples_bytes, dtype="<i2").reshape(-1, 2) for r in of_iqs])
    assert len(of_samples) == 2048, f"Expected 2048 on-frame samples, got {len(of_samples)}"
    sc0 = of_iqs[0].first_sample_cnt
    assert of_iqs[0].tap_mode == 3
    assert sc0 <= of_pkts[0].frame.toa_samples <= (sc0 + 2048)
    assert np.array_equal(of_samples, iq16[sc0 : sc0 + 2048])
