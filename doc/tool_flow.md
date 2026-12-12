# Multi-Vendor FPGA Tool Flow & Verification Guide

This document defines the vendor-agnostic FPGA development, SpinalHDL synthesis, simulation, and CI workflow for targeting multiple FPGA families (AMD/Xilinx, Intel/Altera, Lattice, Microchip PolarFire) from a single ADS-B receiver codebase.

---

## 1. Core Design Principle: Core vs. Shell Separation

Roughly **95%** of a `more1090`-class receiver (**Stages 0–6a**: gated DC blocker, 896-pt overlapped FFT, masked 1D peak detector, ring buffer, 2-pass mixer/phase sync, Manchester matched filter, overlapped sliding CRC-24, validation, and 256-bit AXI4-Stream frame serializer) is **100% vendor-agnostic**. Only **~5%** (**Stage 6b**) belongs in per-board vendor shells:

```mermaid
flowchart TB
    CORE["SpinalHDL Vendor-Agnostic DSP Core (Stages 0–6a: AXI4-Stream In/Out, Inferred BRAM & <=18x18 DSP)"]
    CORE --> XIL["Xilinx Shell (Vivado Tcl BD: MMCM, XDC, AD936x / AXI-DMA)"]
    CORE --> INT["Intel Shell (Quartus/Qsys Tcl: PLL, SDC, HPS DDR3 / LMS6002D / FX3)"]
    CORE --> LAT["Lattice Shell (Minimal Verilog + LPF: EHXPLLL, Yosys/nextpnr-ecp5)"]
    CORE --> MCH["Microchip Shell (Libero Tcl: PF_CCC, PDC/SDC)"]
```

- **DSP Core (`hw/spinal/`):** Emits clean, deterministic Verilog-2005 (`AdsbRxCore.v` + static ROM `.hex` files) via FuseSoC's build generator; zero vendor primitives, zero vendor IP wizards.
- **Target Shells (`targets/<board>/`):** Clocking (PLL/MMCM/CCC), 2-FF async-assert/sync-deassert reset bridge gated by PLL `locked`, CDC timing constraints (`.xdc`, `.sdc`, `.lpf`, `.pdc`), and physical I/O (AD9361/AD9363, LMS6002D, FX3 USB 3.0, DDR3/AXI-DMA, UART/SPI/GbE).

---

## 2. Selected Multi-Vendor Tool Stack

| Layer | Selected Tools | Role in This Project |
| :--- | :--- | :--- |
| **Build & Target Orchestration** | **FuseSoC + Edalize** + **`mill` (`./millw`)** | `targets/fusesoc/generators/spinal_gen.py` invokes `./millw` to elaborate target-parameterized Verilog + `.hex` ROMs into the build directory (never committing stale generated RTL to git). Edalize drives **Verilator, Yosys+nextpnr-ecp5, Vivado, Quartus, and Libero**. |
| **Board Shells** | **Native Vendor Tcl / Minimal Verilog** *(LiteX optional for pure-FPGA Ethernet/DDR3 only)* | Vivado Tcl Block Designs for Zynq-7020 (AntSDR/PYNQ-Z2), Quartus/Qsys Tcl for Cyclone V (DE0-Nano-SoC/bladeRF), and a minimal ~40-line Verilog shell for the ECP5 CI canary. LiteX is **not** used on Zynq/Cyclone V SoC or CI canary targets to avoid driver/shell friction. |
| **HDL / RTL Generation** | **SpinalHDL (Scala)** *(selected)* | Computes quarter-wave twiddle ROMs and the offline **2-slot-bucket static Cuckoo Hash ROM** (`2 × 2048 × 54-bit`) or 1-bit Soft-Chase ROM behind a selectable `CrcCorrector` trait; provides compile-time width/CDC checks and `Stream`/`Flow` pipelining; emits **clean, hierarchical Verilog-2005**. |
| **Verification & Golden Reference** | **SpinalSim** + **Python (`cocotb` + `pytest` + NumPy)** + **C++ Verilator Harness** | 3-tier verification comparing fixed-point RTL against pinned Rust `more1090` + `more1090-simulator` outputs. |
| **Fast CI Lint & Portability Canary** | **Verilator `--lint-only`** + **Yosys + `nextpnr-ecp5` (`LFE5U-85F`)** | Runs in minutes in a pinned Docker CI container with automated `DP16KD` / `MULT18X18D` inference & fmax gates. |

### 2.1 Amaranth HDL vs. SpinalHDL Tradeoffs

> **Project Decision:** Use **SpinalHDL (built with `mill`/`./millw`)** for the core RTL and **Python (`cocotb` + `pytest` + NumPy + `more1090-simulator`)** for DSP golden modeling and Verilator-backed verification.

| Dimension | Amaranth HDL (Python) | SpinalHDL (Scala) *(Selected for RTL)* |
| :--- | :--- | :--- |
| **Language & Ecosystem** | **Python** — single language across NumPy, RTL, and `cocotb`; zero JVM tooling. | **Scala (JVM)** — steeper initial setup; fast incremental builds via `./millw` daemon. |
| **Type Safety** | Dynamic Python typing; shape/width checks run at elaboration time. | **Strong static typing** (`UInt`, `SInt`, `AFix`, `Stream[T]`); catches width, sign, handshake, and CDC errors at compile time. |
| **Fixed-Point & Streaming** | Modern `amaranth.lib.stream` & `lib.wiring`; no built-in fixed-point math library in core. | Built-in `AFix`/`SFix` and mature `Stream[T]` (AXI4-Stream) / `Flow[T]` with `.stage()`, `.s2mPipe()`, `.queue()` for clean timing cuts. |
| **Generated Verilog Quality** | Emits via Yosys RTLIL → **flattened, machine-generated Verilog** (harder to read in Vivado/Quartus timing reports or ILA/SignalTap). | Emits **clean, hierarchical, human-readable Verilog-2005 *and* VHDL** directly (no Yosys dependency), making multi-vendor timing and inference debug straightforward. |
| **Simulation** | Built-in Python sim + Verilator/`cocotb`. | Supports **SpinalSim** (fast Scala+Verilator micro-unit tests) **and** **Python `cocotb` + Verilator** against emitted Verilog. |

---

## 3. SpinalHDL Cross-Vendor Synthesis & Portability Rules

Follow these concrete SpinalHDL idioms in `hw/spinal/` so Vivado, Quartus, Yosys/`nextpnr-ecp5`, and Libero all infer identical native BRAM and DSP primitives:

### 3.1 `SpinalConfig` & Portable Reset Strategy
- **Synchronous Control Reset + Reset-Free Datapaths:** Xilinx DSP48E1 internal A/B/M/P registers only support synchronous reset, Cyclone V DSPs only support async clear, and Yosys ECP5 `MULT18X18D` often fails to pack registers carrying *any* reset. Therefore:
  - **Control registers** (FSMs, `valid` chains, counters, FIFO pointers, CSRs): `RegInit` with `ResetKind.SYNC`, `resetActiveLevel = LOW` (`aresetn`, matching AXI4-Stream natively).
  - **Datapath registers** (DSP A/B/M/P stages, BRAM `DO_REG` output regs, and the 127-sample SDF FFT shift-register delay lines): **NO reset** (`RegNext` / `Reg` without `.init`) — essential for DSP packing, BRAM `DO_REG` absorption, and `SRLC32E` / `ALTSHIFT_TAPS` inference.
- **Standard `SpinalConfig`:**
  ```scala
  SpinalConfig(
    mode = Verilog,
    targetDirectory = outDir,
    globalPrefix = "adsb_",          // Prevents StreamFifo/BufferCC name collisions in Vivado/Qsys!
    inlineRom = false,               // CRITICAL: never emit giant combinational case() ROMs!
    oneFilePerComponent = false,     // Single AdsbRxCore.v for FuseSoC/Verilator/Yosys
    headerWithDate = false,          // Deterministic output for CI diff checks
    anonymSignalPrefix = "tmp",
    defaultClockDomainFrequency = FixedFrequency(128 MHz),
    defaultConfigForClockDomains = ClockDomainConfig(
      clockEdge = RISING,
      resetKind = SYNC,
      resetActiveLevel = LOW         // Matches AXI4-Stream aresetn
    )
  )
  ```

### 3.2 Block RAM & Large Static ROM Inference Rules
1. **Simple Dual-Port (`dontCare`) & Power-of-2 Depths:**
   - Instantiate 8 separate power-of-2 banks (`Seq.fill(8)(Mem(ComplexWord(), 2048))` — `2048` uses the exact same BRAM count as `1792` while eliminating out-of-bounds muxes and non-byte-aligned write-mask failures).
   - Always use `mem.readSync(rAddr, rEn, readUnderWrite = dontCare)` (never `readAsync` or `writeFirst`/`READ_FIRST`) wrapped in a reset-free `RegNext(...)` so every vendor packs the hard BRAM output register (`DOA_REG` / `OUTREG` / `R_DOUT_REG`, saving ~1.5–2.5 ns).
   - Attach multi-vendor attributes (ignored cleanly by non-matching tools):
     ```scala
     mem.addAttribute("ram_style", "block")        // Vivado & Yosys
     mem.addAttribute("ramstyle", "no_rw_check")   // Quartus M10K/M9K
     mem.addAttribute("syn_ramstyle", "block_ram") // Libero / Synplify Pro
     ```
2. **Large Static ROMs (Cuckoo Tables & Pre-Twiddle LUTs):**
   - **Never set `inlineRom = true`** — on a 2K×54 or 8K×27 Cuckoo ROM, `inlineRom = true` emits giant combinational `case()` muxes that blow up Yosys elaboration into LUTs.
   - **Avoid SpinalHDL's default hierarchical `.bin` `$readmemb` paths:** Wrap the static 2-slot Cuckoo ROM banks (`2 × 2048 × 54-bit`, asserting `require(slotBits == 27)` at elaboration!) in a tiny parameterized leaf `BlackBox` (`cuckoo_rom_bank.v`) using `$readmemh(INIT_FILE, rom)` with clean deterministic filenames (`cuckoo_t0.hex`, `cuckoo_t1.hex`) emitted by Scala and tracked in FuseSoC with `file_type: user` + `copyto` into the build/sim workdir.

### 3.3 Signed `≤18×18` DSP Inference Rules
- **Strictly `≤18`-Bit Signed Multiplier Operands:** Xilinx DSP48E1 (`25×18`) masks 19-bit operands, whereas **ECP5 `MULT18X18D`, Cyclone IV/V, and PolarFire split 19-bit multiplies across 2 DSP slices**.
  - Use **standard 4-multiplier complex multiplies** (avoid Gauss 3-mult pre-add 19-bit growth) wrapped in audited leaf components (`DspMul18`, `DspMac18`, `ComplexMul18`) with `require(a.getWidth <= 18 && b.getWidth <= 18)`.
  - Use `AFix` at stage boundaries for scaling clarity, but drop to explicit `SInt(<=18 bits)` inside DSP leaf components. **Never place `.rounded(ROUNDTOEVEN)` or `.sat(...)` combinatorially between multiply and accumulate** — inject constant half-LSB rounding bias into the DSP post-adder (`pReg := mReg + bias`) and perform tie-breaking/saturation in a separate `RegNext` stage *after* `pReg`.
- **Avoid Vendor DSP IP Wizards:** Implement the 128-pt Radix-2² SDF FFT, quarter-wave LUT NCO, and FIFOs directly in `hw/spinal/` for bit-exact equivalence across vendors.

---

## 4. Free Vendor Toolchain Coverage

Every primary FPGA family analyzed in [fpga_architecture.md](fpga_architecture.md) is supported by a **free** synthesis and place-and-route toolchain:

| Vendor / Family | Supported Candidate Parts | Synthesis & P&R Toolchain | License |
| :--- | :--- | :--- | :---: |
| **Lattice ECP5** | `LFE5U-45F`, `LFE5U-85F` | **Yosys + `nextpnr-ecp5` + Project Trellis** *(100% OSS, CI canary)* | Free (OSS) |
| **AMD/Xilinx 7-Series** | `XC7A35T`, `XC7A50T`, `XC7S50`, `XC7A100T`, `XC7Z010`, `XC7Z020` | **Vivado Standard Edition** | Free |
| **Intel Cyclone IV / V** | `EP4CE22`, `EP4CE40`, `EP4CE115`, `5CSEMA4`, `5CEFA4`, `5CEFA9` | **Quartus Prime Lite Edition** *(includes `5CEFA9` free)* | Free |
| **Microchip PolarFire** | `MPF100T` *(up to `MPF300T`)* | **Libero SoC Silver** | Free |

---

## 5. Core Interface & Verification Architecture

### 5.1 AXI4-Stream & CSR Interface Contract
- **Clocking:** Single fabric clock `aclk` (128 MHz universal baseline; 160–200 MHz optional) + synchronous `aresetn`.
- **`s_axis_iq` (32-bit AXI4-Stream, non-blocking real-time):** `tdata[15:0]` = signed 16-bit `I`, `tdata[31:16]` = signed 16-bit `Q`. Stage 1's ping-pong buffer keeps `tready == 1` 100% of the time at real-time 8 Msps (while retaining `tready` for AXI4-Stream compliance and paced DDR3 DMA replay). The internal 48-bit sample counter increments **strictly on `tvalid && tready`**. Expose sticky overflow flags/counters (`iq_overflow`, `trig_fifo_overflow`, `trig_stale_drop`, `frame_drop`).
- **`m_axis_frame` (32-bit AXI4-Stream, 8-beat / 256-bit Frame with `tlast`, backed by 16–32 frame FIFO):**
  - **Beats 0–3:** `payload[111:0]` (DF17/18 MSB-first) + `flags[15:0]` (`err_bits[1:0]`, `df[4:0]`, `icao_hit`, `shift_ambig`, `iq_ovf`, `trig_ovf`, `rsvd[4:0]`).
  - **Beats 4–5:** `toa_samples_uq48_16[63:0]` (48-bit sample count + 16-bit fractional sample ≈ 1.9 ps resolution).
  - **Beat 6:** `freq_norm_q1_31[31:0]` (signed `Q1.31` cycles/sample ≈ 0.00186 Hz resolution).
  - **Beat 7 (`tlast=1`):** `cn0_dbhz_q8_8[15:0]` (signed `Q8.8` dB·Hz via ~100-LUT piecewise-linear `log2`, <0.05 dB error) + `seq_num[15:0]`.
- **Optional `s_axil_ctrl` (32-bit AXI4-Lite CSR):** Detection threshold, Mode-S bin window (LO offset), DC notch mask, ICAO cache / 2-bit CRC / soft-gate enables, sticky drop counters, build SHA. Reset defaults support standalone pure-FPGA operation with `s_axil_ctrl` tied idle.

### 5.2 Three-Tier Verification & Golden-Reference Flow

```mermaid
flowchart LR
    SIM["more1090-simulator (8 Msps Synthetic IQ + Collisions + DME/Mode-A/C)"] --> REF["more1090 (Pinned Rust Golden Reference)"]
    SIM --> QNT["12-bit & 16-bit Quantizer (+ Clipping / LO Offset)"]
    QNT --> DUT["SpinalHDL Emitted Verilog (Verilator)"]
    REF --> CMP["Automated Pass/Fail Equivalence Checker (Delta C/N0, TOA, Freq, FPR)"]
    DUT --> CMP
```

| Verification Tier | Engine | Scope & Runtime Strategy |
| :--- | :--- | :--- |
| **Tier 1 — Micro-Unit Tests** | **SpinalSim (Scala + Verilator)** via `./millw adsb.test` | Per-commit (<30 s): exhaustive check of all 6,328 Cuckoo ROM syndromes + 100k negatives; 128-pt SDF FFT tone/impulse; 8-bank rotator; ring-buffer stale guard; Manchester MF; AXI-Stream handshakes. |
| **Tier 2 — Directed System Tests** | **Python `cocotb` + `pytest-xdist` + Verilator** | Every PR (1–2 min): single/multi-packet decode, ±1 MHz carrier sweep, **12-bit ADC quantization + `-3 dBFS` near-far clipping + `+500 kHz` LO offset + Mode-A/C/DME interference**, 2-packet collisions, backpressure recovery. **Never wake Python every `aclk`:** step `s_axis_iq` via `ClockCycles(aclk, CLK_DIV)` and monitor output via `RisingEdge(dut.m_axis_frame_tvalid)`; compile with `--x-initial unique --x-assign unique` and keep FST tracing off unless debugging. |
| **Tier 3 — Monte Carlo & Multi-Second SigMF** | **Dedicated Non-Tracing `-O3` C++ Verilator Harness** (`sim/verilator_harness/`, invoked from `pytest`) | Merge-to-`main` / Nightly: omits `--trace` completely (+15–25% faster than runtime-disabled tracing), runs at `CLK_DIV=16` (128 MHz mode), chunks multi-second SigMF captures across CPU cores, and outputs `frames.jsonl` + `stats.json` (plus separate `-fst` debug binary for windowed dumps). |

### 5.3 Quantitative Pass/Fail Criteria vs. Pinned Rust `more1090`

1. **Sensitivity Curve (`more1090-simulator`, $C_{\text{avg}}/N_0 = 60\text{–}74\text{ dB}\cdot\text{Hz}$, 1 dB step, ≥200 frames/point — noting ~63 dB·Hz detection knee vs. ~66–70 dB·Hz decode knee):**
   - **Pass:** $\Delta C/N_0 \le 0.25\text{ dB}$ (target $\le 0.15\text{ dB}$) vs. floating-point `more1090` at both 50% and 90% decode probability.
   - **High-SNR & Near-Far ($\ge 72\text{ dB}\cdot\text{Hz}$, ±1 MHz, 12-bit quantized + `-3 dBFS` / `-65 dBFS` interleaving):** $\ge 99.8\%$ exact 112-bit payload match.
2. **TOA Accuracy:** RMSE $\le 15\text{ ns}$ (0.12 samples) and $|\Delta\text{TOA}_{\text{RTL-ref}}| \le 25\text{ ns}$ (99th pct) at $\ge 70\text{ dB}\cdot\text{Hz}$; $\le 62.5\text{ ns}$ (0.5 samples, 95th pct) at $66\text{–}70\text{ dB}\cdot\text{Hz}$.
3. **Carrier Frequency Accuracy:** $|\Delta f_{\text{RTL-ref}}| \le 250\text{ Hz}$ (99th pct) at $\ge 70\text{ dB}\cdot\text{Hz}$; $\le 600\text{ Hz}$ (95th pct) at $66\text{–}70\text{ dB}\cdot\text{Hz}$.
4. **$C/N_0$ Accuracy:** $|\Delta \widehat{C/N_0}| \le 0.5\text{ dB}$ (95th pct), mean bias $\le 0.2\text{ dB}$ across $66\text{–}85\text{ dB}\cdot\text{Hz}$.
5. **False-Positive & Shift-Duplicate Rejection:** Pure AWGN (1.0 s = 8M samples): **0** false frames in 0/1-bit mode; **$\le 0.1$/s** in soft-gated 2-bit mode with DF17/18 + ICAO cache. **0** shift-duplicate emissions within ±120 µs of a valid burst.
6. **Collisions & Multi-Second SigMF (Nightly):** 2-packet collision decode yield $\ge 98\%$ of `more1090`; 20 s real capture valid frame count within $\pm 1.5\%$ ($\ge 98\%$ payload intersection).

### 5.4 Containerized 3-Tier CI Pipeline

- **Pinned CI Image (`ghcr.io/<org>/adsb-fpga-ci`):** JDK 21 + pre-warmed Coursier/`mill` cache, pinned **OSS CAD Suite** (`yosys`, `nextpnr-ecp5`, `ecppack`, `verilator`), Python 3.12 (`cocotb`, `pytest`, `pytest-xdist`, `numpy`, `scipy`, `sigmf`, `fusesoc`, `edalize`), and pre-compiled pinned Rust `more1090` + `more1090-simulator`.
- **PR Gate (~3–5 min):** `./millw adsb.test` → FuseSoC/SpinalHDL emit → `verilator --lint-only -Wall --Werror-WIDTH --Werror-LATCH --Werror-UNDRIVEN --Werror-UNUSEDSIGNAL` → `pytest -n auto sim/tests/directed` → **ECP5 Canary (`LFE5U-85F-6BG381C` via Yosys + `nextpnr-ecp5`)** parsing `stat -json` & timing log to **fail immediately** if `DP16KD` (EBR18) or `MULT18X18D` counts deviate (catching ROM/DSP inference regressions), `LUT4 > 40,000`, or **`fmax < 128 MHz`**.
- **Merge-to-`main` (~10–20 min):** Non-tracing `-O3` C++ Verilator harness → full fixed-$C/N_0$ Monte Carlo sweep + 1 s AWGN + 2-packet collisions vs. `more1090` → publish sensitivity curve & resource trend artifacts.
- **Nightly / Release:** Chunked multi-second SigMF regression + publish versioned `adsb_core_rtl_<gitsha>.tar.gz` (`AdsbRxCore.v` + `*.hex` + standalone `.core` + SHA256) for offline Vivado/Quartus lab workstations.

---

## 6. Recommended Repository Structure

```text
ads-b_project/
├── hw/
│   └── spinal/                     # SpinalHDL (Scala) source + build.mill & ./millw
│       ├── core/                   # Stages 0–6a (DC block, SDF FFT, 8-bank ring, Stage 2–5, framing)
│       ├── dsp/                    # Audited <=18x18 DSP leaves, SDP BRAM wrapper, Cuckoo ROM BlackBox
│       └── cdc/                    # Portable 2-FF sync & Gray-coded async FIFO
├── rtl/
│   └── generated/                  # .gitignore'd build output (populated by FuseSoC spinal_gen.py)
├── targets/
│   ├── fusesoc/
│   │   ├── generators/spinal_gen.py
│   │   └── *.core                  # Core + board target manifests
│   ├── ulx3s_85f/                  # ECP5 minimal Verilog + LPF (128 MHz OSS CI canary)
│   ├── antsdr_e200/                # Primary SDR+FPGA target (Zynq-7020 Vivado Tcl BD + AD9363)
│   ├── pynq_z2/                    # Zynq-7020 1GbE HIL-replay / custom IF-ADC shell
│   ├── de0_nano_soc/               # Cyclone V Qsys Tcl (HPS DDR3 1GbE HIL-replay / pure-FPGA)
│   ├── arty_s7_50/                 # Spartan-7 standalone pure-FPGA shell
│   └── bladerf_x115/               # Cyclone IV 128 MHz + LMS6002D (16->8 Msps DDC) + FX3 shell
├── sim/
│   ├── golden_model/               # Bit-accurate Python/NumPy fixed-point model
│   ├── tests/                      # cocotb + pytest directed & protocol suites
│   └── verilator_harness/          # Non-tracing -O3 C++ SigMF/Monte Carlo harness
└── doc/
    ├── adsb_receiver_research.md
    ├── fpga_architecture.md
    ├── tool_flow.md
    └── architecture_review.md
```

---

## 7. Suggested Bring-Up Sequence

1. **Build Golden Reference & Fixed-Point Model:** Run `more1090-simulator` + `more1090` to generate fixed-$C/N_0$, collision, 12-bit clipped, and Mode-A/C/DME SigMF datasets; validate the bit-accurate Python fixed-point model (`sim/golden_model/`) within $\le 0.15\text{ dB}$ of floating-point `more1090`.
2. **Implement & Verify Core in SpinalHDL:** Build `hw/spinal/` stage-by-stage with SpinalSim micro-unit tests and `cocotb` + Verilator system tests against the pass/fail thresholds in §5.3.
3. **Lock In CI Portability Canary Early:** Wire FuseSoC + `spinal_gen.py` → Yosys + `nextpnr-ecp5` (`LFE5U-85F-6`, 128 MHz) with automated `DP16KD` / `MULT18X18D` assertions.
4. **Deploy to Target Hardware Shells:** Drop the verified Verilog + `.hex` outputs into Vivado (`AntSDR E200` / `PYNQ-Z2`) and Quartus (`DE0-Nano-SoC` / `bladeRF`) without touching `hw/spinal/core/`.
