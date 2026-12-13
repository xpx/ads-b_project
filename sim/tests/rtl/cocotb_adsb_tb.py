"""Tier 2 cocotb 2.x directed system testbench for AdsbRxCore (Stages 0–6a + AXI4-Lite CSR).

Follows doc/tool_flow.md §5.2:
- Never wakes Python every aclk: drives s_axis_iq via ClockCycles(aclk, 16) and monitors
  m_axis_frame via RisingEdge(m_axis_frame_tvalid).
- Cross-checks RTL frames directly against both ground truth and AdsbRxGoldenModel.
"""

from __future__ import annotations

import math

import cocotb
import numpy as np
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from sim.golden_model.config import ModelConfig, RuntimeCsr
from sim.golden_model.fixed_point import quantize_adc
from sim.golden_model.pipeline import AdsbRxGoldenModel
from sim.golden_model.reference import evaluate_against_truth
from sim.golden_model.stage6a_framing import DecodedFrame
from sim.golden_model.synth import (
    BurstSpec,
    add_cw_spur,
    add_dme_pulse_pair,
    add_mode_ac_reply,
    generate_awgn,
    make_valid_df17_payload,
    synthesize_modes_burst,
)

CLK_DIV = 16
FS_HZ = 8_000_000.0
BIN_SPACING_HZ = FS_HZ / 1792.0


async def reset_dut(dut) -> None:
    """Start 128 MHz clock and apply clean synchronous active-low aresetn."""
    cocotb.start_soon(Clock(dut.aclk, 7812, unit="ps").start())
    dut.aresetn.value = 0
    dut.s_axis_iq_tdata.value = 0
    dut.s_axis_iq_tvalid.value = 0
    dut.m_axis_frame_tready.value = 1

    dut.s_axil_ctrl_awaddr.value = 0
    dut.s_axil_ctrl_awvalid.value = 0
    dut.s_axil_ctrl_wdata.value = 0
    dut.s_axil_ctrl_wstrb.value = 0xF
    dut.s_axil_ctrl_wvalid.value = 0
    dut.s_axil_ctrl_bready.value = 1
    dut.s_axil_ctrl_araddr.value = 0
    dut.s_axil_ctrl_arvalid.value = 0
    dut.s_axil_ctrl_rready.value = 1

    await ClockCycles(dut.aclk, 8)
    dut.aresetn.value = 1
    await ClockCycles(dut.aclk, 4)


async def axil_write(dut, addr: int, data: int) -> None:
    """Single 32-bit AXI4-Lite CSR write."""
    dut.s_axil_ctrl_awaddr.value = addr & 0xFF
    dut.s_axil_ctrl_wdata.value = data & 0xFFFFFFFF
    dut.s_axil_ctrl_wstrb.value = 0xF
    dut.s_axil_ctrl_awvalid.value = 1
    dut.s_axil_ctrl_wvalid.value = 1
    while True:
        await RisingEdge(dut.aclk)
        if int(dut.s_axil_ctrl_awready.value) and int(dut.s_axil_ctrl_wready.value):
            break
    dut.s_axil_ctrl_awvalid.value = 0
    dut.s_axil_ctrl_wvalid.value = 0
    while True:
        await RisingEdge(dut.aclk)
        if int(dut.s_axil_ctrl_bvalid.value):
            break
    await RisingEdge(dut.aclk)


async def axil_read(dut, addr: int) -> int:
    """Single 32-bit AXI4-Lite CSR read."""
    dut.s_axil_ctrl_araddr.value = addr & 0xFF
    dut.s_axil_ctrl_arvalid.value = 1
    while True:
        await RisingEdge(dut.aclk)
        if int(dut.s_axil_ctrl_arready.value):
            break
    dut.s_axil_ctrl_arvalid.value = 0
    while True:
        await RisingEdge(dut.aclk)
        if int(dut.s_axil_ctrl_rvalid.value):
            val = int(dut.s_axil_ctrl_rdata.value) & 0xFFFFFFFF
            break
    await RisingEdge(dut.aclk)
    return val


async def configure_csr(dut, csr: RuntimeCsr) -> None:
    """Write a RuntimeCsr configuration into AdsbRxCore over s_axil_ctrl."""
    ctrl = (
        (1 if csr.enable_dc_blocker else 0)
        | ((1 if csr.enable_dc_notch else 0) << 1)
        | ((1 if csr.enable_spur_blanker else 0) << 2)
        | ((1 if csr.enable_1bit_crc else 0) << 3)
        | ((1 if csr.enable_2bit_crc else 0) << 4)
        | ((1 if csr.enable_soft_gate else 0) << 5)
        | ((1 if csr.enable_icao_cache else 0) << 6)
        | ((1 if csr.require_icao_hit_for_2bit else 0) << 7)
    )
    stage0_cfg = (csr.dc_alpha_shift & 0xF) | ((csr.dc_gate_thresh & 0xFFFF) << 16)
    lo_bin = round(csr.lo_offset_hz / BIN_SPACING_HZ) & 0xFFF
    half_bw_bins = int(csr.modes_half_bw_hz / BIN_SPACING_HZ) & 0x7FF
    stage2_band = lo_bin | (half_bw_bins << 12) | ((csr.dc_notch_half_bins & 0xF) << 24)
    det_q8 = round((10.0 ** (csr.det_snr_db / 10.0)) * 256.0) & 0xFFFF
    pre_q8 = round((10.0 ** (csr.persist_pre_snr_db / 10.0)) * 256.0) & 0xFFFF
    spur_q8 = round((10.0 ** (csr.spur_thresh_db / 10.0)) * 256.0) & 0xFFFF
    stage2_thresh = det_q8 | (pre_q8 << 16)
    stage2_spur = (
        spur_q8
        | ((csr.spur_alpha_shift & 0xF) << 16)
        | ((csr.os_cfar_alpha_shift & 0xF) << 20)
        | ((csr.min_persist_hops & 0xF) << 24)
    )
    stage5_cfg = (csr.soft_gate_coeff & 0xFF) | ((csr.dup_suppress_samples & 0xFFFF) << 16)
    lo_q1_31 = round((csr.lo_offset_hz / FS_HZ) * (1 << 31)) & 0xFFFFFFFF

    await axil_write(dut, 0x00, ctrl)
    await axil_write(dut, 0x04, stage0_cfg)
    await axil_write(dut, 0x08, stage2_band)
    await axil_write(dut, 0x0C, stage2_thresh)
    await axil_write(dut, 0x10, stage2_spur)
    await axil_write(dut, 0x14, stage5_cfg)
    await axil_write(dut, 0x18, lo_q1_31)


async def run_iq_stream(
    dut,
    iq_cf32: np.ndarray,
    adc_bits: int = 12,
    random_backpressure: bool = False,
) -> list[DecodedFrame]:
    """Stream quantized IQ through s_axis_iq at CLK_DIV=16 and capture m_axis_frame packets."""
    q_i, q_q = quantize_adc(iq_cf32, adc_bits=adc_bits, align_msb=True)
    words = ((q_q.astype(np.int64) & 0xFFFF) << 16) | (q_i.astype(np.int64) & 0xFFFF)
    words_list = words.tolist()

    frames: list[DecodedFrame] = []
    stop_flag = [False]

    async def monitor_frames() -> None:
        beats: list[int] = []
        rng = np.random.default_rng(999)
        while not stop_flag[0]:
            if int(dut.m_axis_frame_tvalid.value) == 0:
                await RisingEdge(dut.m_axis_frame_tvalid)
                if stop_flag[0]:
                    break
            # Drain active packet beats (optionally applying random tready backpressure)
            while not stop_flag[0]:
                if random_backpressure:
                    dut.m_axis_frame_tready.value = int(rng.integers(0, 2))
                await RisingEdge(dut.aclk)
                if int(dut.m_axis_frame_tvalid.value) and int(dut.m_axis_frame_tready.value):
                    beats.append(int(dut.m_axis_frame_tdata.value) & 0xFFFFFFFF)
                    if int(dut.m_axis_frame_tlast.value):
                        assert len(beats) == 8, f"Expected 8 beats, got {len(beats)}"
                        frames.append(DecodedFrame.unpack_beats(beats, fs_hz=FS_HZ))
                        beats.clear()
                        if int(dut.m_axis_frame_tvalid.value) == 0:
                            break
                elif int(dut.m_axis_frame_tvalid.value) == 0:
                    break
        dut.m_axis_frame_tready.value = 1

    mon_task = cocotb.start_soon(monitor_frames())

    # Stream samples at 1 sample / 16 aclk cycles (only 2 Python wakeups per sample)
    for w in words_list:
        dut.s_axis_iq_tdata.value = w
        dut.s_axis_iq_tvalid.value = 1
        await RisingEdge(dut.aclk)
        assert int(dut.s_axis_iq_tready.value) == 1, "Unexpected s_axis_iq backpressure at 8 Msps!"
        dut.s_axis_iq_tvalid.value = 0
        await ClockCycles(dut.aclk, CLK_DIV - 1)

    # Drain pipeline tail
    dut.m_axis_frame_tready.value = 1
    await ClockCycles(dut.aclk, 6000)
    stop_flag[0] = True
    mon_task.cancel()
    return frames


@cocotb.test()
async def test_rtl_carrier_sweep_fractional_toa_and_preamble_phase_jump(dut) -> None:
    """Directed Test 1: +-1 MHz carrier sweep, fractional TOA, preamble phase jump vs golden model."""
    await reset_dut(dut)
    assert await axil_read(dut, 0x7C) == 0x41445342

    rng = np.random.default_rng(1001)
    n_samples = 128 * 320
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    freqs = [-950_000.0, -412_345.0, -75_123.0, 52_789.0, 487_654.0, 960_000.0]
    truth: list[BurstSpec] = []
    for idx, f_hz in enumerate(freqs):
        toa = 2_400.0 + idx * 5_600.0 + float(rng.uniform(-0.48, 0.48))
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng, df=17 if idx % 2 == 0 else 18),
            toa_payload_samples=toa,
            freq_hz=f_hz,
            cn0_avg_dbhz=76.0,
            phase_rad=float(rng.uniform(-math.pi, math.pi)),
            preamble_phase_offset_rad=float(rng.uniform(-math.pi, math.pi)),
        )
        truth.append(spec)
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)

    rtl_frames = await run_iq_stream(dut, iq, adc_bits=12)
    gm_res = AdsbRxGoldenModel(ModelConfig()).process_cf32(iq, adc_bits=12, align_msb=True)

    metrics = evaluate_against_truth(rtl_frames, truth)
    assert metrics.matched == len(truth), f"RTL matched {metrics.matched}/{len(truth)}"
    assert metrics.false_positives == 0
    assert metrics.shift_duplicates == 0
    assert metrics.toa_rmse_ns < 15.0
    assert metrics.freq_p95_hz < 250.0
    assert abs(metrics.cn0_bias_db) < 0.30
    assert {f.payload_112 for f in rtl_frames} == {f.payload_112 for f in gm_res.frames}
    # Cross-check RTL vs Python golden model per matched payload
    gm_by_pay = {f.payload_112: f for f in gm_res.frames}
    for rf in rtl_frames:
        gf = gm_by_pay[rf.payload_112]
        assert abs(rf.toa_samples - gf.toa_samples) < 0.02, f"TOA RTL-GM diff: {rf.toa_samples} vs {gf.toa_samples}"
        assert abs(rf.freq_hz - gf.freq_hz) < 15.0, f"Freq RTL-GM diff: {rf.freq_hz} vs {gf.freq_hz}"
        assert abs(rf.cn0_dbhz - gf.cn0_dbhz) < 0.15, f"CN0 RTL-GM diff: {rf.cn0_dbhz} vs {gf.cn0_dbhz}"


@cocotb.test()
async def test_rtl_zero_if_500khz_lo_offset_and_dc_leakage(dut) -> None:
    """Directed Test 2: Zero-IF +500 kHz LO offset + DC leakage configured over s_axil_ctrl."""
    await reset_dut(dut)
    csr = RuntimeCsr(
        enable_dc_blocker=True,
        dc_alpha_shift=9,
        dc_gate_thresh=2_500,
        lo_offset_hz=500_000.0,
    )
    await configure_csr(dut, csr)

    rng = np.random.default_rng(1002)
    n_samples = 128 * 350
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)
    iq += 0.025 - 0.018j  # Strong -30 dBFS Zero-IF DC offset

    rf_offsets = [-800_000.0, -45_000.0, 0.0, 48_000.0, 750_000.0]
    truth: list[BurstSpec] = []
    for idx, f_rf in enumerate(rf_offsets):
        toa = 12_000.0 + idx * 5_600.0 + 0.25
        spec = BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=toa,
            freq_hz=f_rf - csr.lo_offset_hz,
            cn0_avg_dbhz=74.0,
            phase_rad=0.8,
        )
        truth.append(
            BurstSpec(
                payload_112=spec.payload_112,
                toa_payload_samples=spec.toa_payload_samples,
                freq_hz=f_rf,
                cn0_avg_dbhz=spec.cn0_avg_dbhz,
            )
        )
        iq += synthesize_modes_burst(spec, n_samples, noise_dbfs=-55.0)

    rtl_frames = await run_iq_stream(dut, iq, adc_bits=12)
    metrics = evaluate_against_truth(rtl_frames, truth)
    assert metrics.matched == len(truth), f"Matched {metrics.matched}/{len(truth)}"
    assert metrics.false_positives == 0
    assert metrics.freq_p99_hz < 250.0


@cocotb.test()
async def test_rtl_open_risk_1_adc_clipped_near_far(dut) -> None:
    """Directed Test 3 (Open Risk #1): Hard-clipped +8/+10 dBFS bursts interleaved with weak 70 dB-Hz."""
    await reset_dut(dut)
    rng = np.random.default_rng(1003)
    n_samples = 128 * 300
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    specs = [
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=3_000.3,
            freq_hz=120_000.0,
            cn0_avg_dbhz=110.0,
            amplitude_override=0.70,
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=10_000.2,
            freq_hz=-230_000.0,
            cn0_avg_dbhz=120.0,
            amplitude_override=2.50,
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=18_000.4,
            freq_hz=310_000.0,
            cn0_avg_dbhz=70.0,
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=26_000.1,
            freq_hz=410_000.0,
            cn0_avg_dbhz=120.0,
            amplitude_override=3.00,
        ),
    ]
    for sp in specs:
        iq += synthesize_modes_burst(sp, n_samples, noise_dbfs=-55.0)

    rtl_frames = await run_iq_stream(dut, iq, adc_bits=12)
    metrics = evaluate_against_truth(rtl_frames, specs)
    assert metrics.matched == len(specs), f"Matched {metrics.matched}/{len(specs)}"
    assert metrics.false_positives == 0
    assert metrics.shift_duplicates == 0


@cocotb.test()
async def test_rtl_open_risk_2_mode_ac_dme_and_cw_spur(dut) -> None:
    """Directed Test 4 (Open Risk #2): Mode-A/C (+-3 MHz), 12 us DME & CW spur rejection via CSR."""
    await reset_dut(dut)
    await configure_csr(dut, RuntimeCsr(min_persist_hops=4))

    rng = np.random.default_rng(1004)
    n_samples = 128 * 320
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)
    iq = add_mode_ac_reply(iq, toa_samples=3_500.0, freq_hz=3_000_000.0, amplitude=0.3)
    iq = add_mode_ac_reply(iq, toa_samples=8_500.0, freq_hz=-3_000_000.0, amplitude=0.3)
    iq = add_dme_pulse_pair(iq, toa_samples=13_500.0, freq_hz=150_000.0, amplitude=0.25)
    iq = add_dme_pulse_pair(iq, toa_samples=20_500.0, freq_hz=-200_000.0, amplitude=0.25)
    iq = add_cw_spur(iq, freq_hz=-400_000.0, power_dbfs=-60.0)

    truth = [
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=26_000.2,
            freq_hz=220_000.0,
            cn0_avg_dbhz=72.0,
        ),
        BurstSpec(
            payload_112=make_valid_df17_payload(rng),
            toa_payload_samples=33_000.4,
            freq_hz=-120_000.0,
            cn0_avg_dbhz=71.0,
        ),
    ]
    for sp in truth:
        iq += synthesize_modes_burst(sp, n_samples, noise_dbfs=-55.0)

    rtl_frames = await run_iq_stream(dut, iq, adc_bits=12)
    metrics = evaluate_against_truth(rtl_frames, truth)
    assert metrics.matched == len(truth), f"Matched {metrics.matched}/{len(truth)}"
    assert metrics.false_positives == 0


@cocotb.test()
async def test_rtl_2packet_collision_and_backpressure(dut) -> None:
    """Directed Test 5: 2-packet collision + random m_axis_frame_tready backpressure + CSR stats."""
    await reset_dut(dut)
    rng = np.random.default_rng(1006)
    n_samples = 128 * 200
    iq = generate_awgn(rng, n_samples, noise_dbfs=-55.0)

    strong = BurstSpec(
        payload_112=make_valid_df17_payload(rng),
        toa_payload_samples=5_000.2,
        freq_hz=150_000.0,
        cn0_avg_dbhz=84.0,
    )
    weak_collider = BurstSpec(
        payload_112=make_valid_df17_payload(rng),
        toa_payload_samples=5_200.0,
        freq_hz=-350_000.0,
        cn0_avg_dbhz=72.0,
    )
    iq += synthesize_modes_burst(strong, n_samples, noise_dbfs=-55.0)
    iq += synthesize_modes_burst(weak_collider, n_samples, noise_dbfs=-55.0)

    rtl_frames = await run_iq_stream(dut, iq, adc_bits=12, random_backpressure=True)
    matched_payloads = {f.payload_112 for f in rtl_frames}
    assert strong.payload_112 in matched_payloads
    assert await axil_read(dut, 0x34) == 0  # STAT_RING_OVR
    assert await axil_read(dut, 0x3C) == 0  # STAT_FRAME_DROP
    assert await axil_read(dut, 0x38) == len(rtl_frames)
