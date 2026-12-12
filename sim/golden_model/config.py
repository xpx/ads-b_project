"""Compile-time core parameters and runtime CSR configuration for the ADS-B golden model.

Mirrors the SpinalHDL AdsbRxConfig and optional AXI4-Lite CSR map specified in
doc/fpga_architecture.md and doc/tool_flow.md.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class CoreParams:
    """Compile-time hardware architecture parameters."""

    fs_hz: float = 8_000_000.0
    clock_hz: float = 128_000_000.0
    clk_div: int = 16  # 128 MHz / 8 Msps
    fft_n: int = 128
    fft_taps: int = 7
    fft_subbin_factor: int = 2
    ring_depth: int = 16_384  # 16k full spec; 8,192 for BRAM-Opt A/B
    ring_stale_margin: int = 256
    trig_fifo_depth: int = 64
    stage4_samples: int = 1_160
    stage4_5_cycles: int = 2_365  # ~18.5 us @ 128 MHz -> ~148 input samples
    combine_mag_shift: int = 2  # Q5.16 -> Q4.14 (18-bit signed) before Mag^2
    crc_mode: Literal["cuckoo_2slot", "chase_2_3"] = "cuckoo_2slot"
    chase_max_lrb: int = 10
    chase_max_errors: int = 3
    icao_cache_size: int = 1_024
    frame_fifo_depth: int = 32

    @property
    def fft_zp_bins(self) -> int:
        return self.fft_n * self.fft_taps * self.fft_subbin_factor  # 1,792

    @property
    def payload_samples(self) -> int:
        return self.fft_n * self.fft_taps  # 896

    @property
    def bin_spacing_hz(self) -> float:
        return self.fs_hz / self.fft_zp_bins  # 4,464.2857 Hz

    @property
    def stage4_5_sample_latency(self) -> int:
        return (self.stage4_5_cycles + self.clk_div - 1) // self.clk_div


@dataclass(frozen=True)
class RuntimeCsr:
    """Runtime-configurable CSR settings (defaults support standalone pure-FPGA mode)."""

    # Stage 0: Gated DC blocker
    enable_dc_blocker: bool = True
    dc_alpha_shift: int = 12  # Leaky integrator shift (2^-12)
    dc_gate_thresh: int = 1_024  # |I| + |Q| gate threshold in Q1.15 LSBs

    # Stage 2: Band mask, spur blanker, OS-CFAR & peak detector
    lo_offset_hz: float = 0.0  # e.g. +500_000.0 for Zero-IF +500 kHz LO offset
    modes_half_bw_hz: float = 1_100_000.0
    dc_notch_half_bins: int = 2  # Masks bins {-2,-1,0,+1,+2} mod 1792
    enable_dc_notch: bool = True
    enable_spur_blanker: bool = True
    spur_alpha_shift: int = 9  # Slow per-bin CW tracker (~512 hops = 8.2 ms; immune to burst self-blanking)
    spur_thresh_db: float = 5.0  # Mask bin if slow bg > global noise + spur_thresh_db
    os_cfar_alpha_shift: int = 7  # Slow temporal noise floor tracker (~128 hops = 2 ms)
    det_snr_db: float = 11.0  # Peak / mean_bin_noise threshold (~63 dB-Hz detection knee)
    min_persist_hops: int = 1  # Set 3-5 to reject short 12 us DME bursts (Open Risk #2)
    persist_pre_snr_db: float = 7.5  # Lower threshold for persistence run counting
    use_sqrt_parabolic: bool = False  # False = 32-entry LUT bias correction; True = |X|

    # Stage 4: Optional 2-half frequency polishing (Open Risk #3)
    enable_2half_freq_polish: bool = False

    # Stage 5: CRC correction, soft gating & validation
    enable_1bit_crc: bool = True
    enable_2bit_crc: bool = True
    enable_soft_gate: bool = True
    # Scale-invariant 2-bit soft gate: mean_approx = sum_llr >> 7 (= 0.875 * true_mean)
    # require (|m_pos| << 7) < soft_gate_coeff * mean_approx -> coeff=96 is exact 3/4 shift-add (0.656 * true_mean)
    soft_gate_coeff: int = 96  # Tuned in Open Risk #4 (0 multipliers in RTL)
    enable_icao_cache: bool = True
    require_icao_hit_for_2bit: bool = False  # Optional strict single-observation 2-bit filter
    dup_suppress_samples: int = 960  # +-120 us shift/multi-trigger duplicate suppression


@dataclass(frozen=True)
class ModelConfig:
    """Combined compile-time and runtime configuration."""

    core: CoreParams = CoreParams()
    csr: RuntimeCsr = RuntimeCsr()
