# Target Resource Usage & Timing Report — Lattice ECP5 `LFE5U-85F-6BG381C` (ULX3S-85F)

- **Target Device:** Lattice ECP5 `LFE5U-85F-6BG381C` (`--85k --package CABGA381 --speed 6`)
- **Board / Top Module:** ULX3S-85F minimal bring-up shell (`adsb_ulx3s_85f_top` wrapping vendor-agnostic `AdsbRxCore`)
- **Profile:** `full_16k` (16,384-sample complex ring buffer, full 1090 MHz ADS-B receiver pipeline Stages 0–6a + AXI4-Lite CSRs)
- **Toolchain:** Pinned local Docker image `adsb-fpga-ci:local` (Yosys `0.71+243`, `nextpnr-ecp5`, Project Trellis `ecppack`, Verilator `5.055`, SpinalHDL `1.14.1`)
- **Canary Status:** **PASS** (`0` warnings, `0` errors, strict `128.0 MHz` timing closure without `--timing-allow-fail`)
- **Bitstream:** `adsb_boards_ulx3s_85f_0.1.0.bit` — `2,136,345` bytes (`2.04 MiB`), non-empty, verified

---

## 1. Device Utilization Summary (`LFE5U-85F-6BG381C`)

Post-place-and-route metrics from `nextpnr_report.json`, `next.log`, `yosys.log`, and the placed Trellis `.config`:

| Resource / Primitive | Used | Available (`85F`) | Utilization | Canary Gate | Status |
| :--- | ---: | ---: | ---: | :--- | :---: |
| **`DP16KD` (18 kbit EBR)** | **90** | 208 | **43.27%** | `89..91` | **PASS** |
| **`MULT18X18D` (18×18 DSP)** | **30** | 156 | **19.23%** | `30..32` | **PASS** |
| **`LUT4` (Yosys logic LUTs)** | **13,768** | 83,640 | **16.46%** | `<= 40,000` | **PASS** |
| **`TRELLIS_COMB` (post-P&R total LUT/carry/RAM)** | **24,316** | 83,640 | **29.07%** | info | — |
| ↳ Logic LUTs (incl. HF-rep clones) | 13,886 | 83,640 | 16.60% | info | — |
| ↳ Carry LUTs (`3,846 CCU2C × 2`) | 7,692 | 83,640 | 9.20% | info | — |
| ↳ Distributed RAM LUTs (`212 TRELLIS_DPR16X4 × 4`) | 848 | 10,455 | 8.11% | info | — |
| ↳ Distributed RAMW LUTs (`212 TRELLIS_DPR16X4 × 2`) | 424 | 20,910 | 2.03% | info | — |
| **`TRELLIS_FF` (nextpnr reported / active fabric)** | **23,080** *(21,248 active)* | 83,640 | **27.59%** *(25.40%)* | info | — |
| **ECP5 `SLICE`s configured** | **18,685** | 41,820 | **44.68%** | info | — |
| **ECP5 `PLC2` tiles configured** | **5,955** | 10,455 | **56.96%** | info | — |
| **`TRELLIS_RAMW`** | **212** | 10,455 | **2.03%** | info | — |
| **`EHXPLLL` (PLL)** | **1** | 4 | **25.00%** | info | — |
| **`DCCA` (Global clock buffers)** | **1** | 56 | **1.79%** | info | — |
| **`TRELLIS_IO` (User I/O pins)** | **26** | 205 | **12.68%** | info | — |
| **`$dlatch` (inferred latches)** | **0** | — | — | `== 0` | **PASS** |
| **Unmapped `$mem*` / `$mul`** | **0 / 0** | — | — | `0 / 0` | **PASS** |

> **Hard-Register Packing Note (`fpga/boards/ulx3s_85f/ecp5_pack_regs.py`):**
> The ECP5-specific `--pre-pack` hook absorbs **1,832 fabric flip-flops** directly into hard block registers without modifying vendor-agnostic RTL (`fpga/core/`):
> - **97 / 180 `DP16KD` read ports** upgraded to `OUTREG` (absorbing **768 FFs**) — verified in `.config` (`OUTREG: 97`, `NOREG: 83`).
> - **30 / 30 `MULT18X18D` DSP blocks** packed with `AB=28, P=30` hard registers (absorbing **1,064 FFs**).
> - **High-fanout replication (`max_fanout=64`)** adds **228** localized clones (`LUT4`: 41 drivers / `+118` clones -> `13,768 + 118 = 13,886` logic LUTs; `TRELLIS_FF`: 65 drivers / `+110` clones -> `22,970 + 110 = 23,080` reported FFs).
> - Because `_disconnect_ff()` disconnects absorbed `TRELLIS_FF` ports rather than erasing cells from `ctx.cells`, `nextpnr-ecp5` reports `23,080` total `TRELLIS_FF` cells while **21,248** (`25.40%`) are active fabric flip-flops (`23,080 - 768 - 1,064 = 21,248`).

---

## 2. Hierarchical Per-Stage Resource Breakdown

Exact post-technology-mapping cell counts extracted from `adsb_boards_ulx3s_85f_0.1.0.json` (100% of cells attributed; column totals match `yosys.log` exactly):

| Module / Pipeline Stage | `LUT4` | `TRELLIS_FF` | `CCU2C` | `PFUMX` | `L6MUX21` | `DPR16X4` | `DP16KD` | `MULT18X18D` | `EHXPLLL` |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `AdsbCsrSlave` (AXI4-Lite CSRs) | 492 | 445 | 127 | 87 | 0 | 0 | 0 | 0 | 0 |
| **Stage 0:** DC Blocker | 788 | 795 | 223 | 205 | 0 | 0 | 0 | 0 | 0 |
| **Stage 1:** Overlapped 128-pt FFT + 7-tap Combine | 3,616 | 8,290 | 1,451 | 436 | 0 | 54 | 35 | 24 | 0 |
| **Stage 2:** Peak Detector + CFAR + Parabolic Est. | 4,012 | 4,740 | 956 | 472 | 34 | 24 | 2 | 2 | 0 |
| **Stage 3:** Ring Buffer + Trigger Queue | 146 | 740 | 105 | 6 | 0 | 0 | 34 | 0 | 0 |
| **Stage 4:** 2-Pass Coherent Demod + CORDIC | 1,549 | 1,673 | 369 | 194 | 0 | 0 | 2 | 4 | 0 |
| **Stage 5a:** Preamble + Viterbi + Soft Gate + ICAO | 2,625 | 5,253 | 578 | 350 | 5 | 134 | 4 | 0 | 0 |
| **Stage 5b:** `CrcCorrector` + Dual-Table Cuckoo ROM | 138 | 313 | 0 | 16 | 0 | 0 | 12 | 0 | 0 |
| **Stage 6a:** AXI-Stream Frame Serializer + FIFO | 228 | 516 | 27 | 8 | 0 | 0 | 1 | 0 | 0 |
| `AdsbRxCore` Top-Level Glue | 6 | 3 | 10 | 1 | 0 | 0 | 0 | 0 | 0 |
| ULX3S-85F Board Shell (PLL, Reset Bridge, I/O) | 168 | 202 | 0 | 11 | 0 | 0 | 0 | 0 | 1 |
| **Total (Yosys Post-Techmap)** | **13,768** | **22,970** | **3,846** | **1,786** | **39** | **212** | **90** | **30** | **1** |

---

## 3. Hard Block & Memory Inventory (`DP16KD`, `MULT18X18D`, `TRELLIS_DPR16X4`)

### 3.1 Block RAM (`DP16KD`: 90 / 208 = 43.27%)

| Stage | Memory / ROM Instance | `DP16KD` | Purpose |
| :--- | :--- | ---: | :--- |
| Stage 1 | `banks_0..7.mem` (8 × 4) | 32 | 8 overlapped FFT output banks (complex sub-bin history) |
| Stage 1 | `pingPongMem.mem` | 1 | 128-sample input ping-pong buffer |
| Stage 1 | `preRom.rom` | 1 | Quarter-wave pre-twiddle NCO ROM (`pretwiddle_qwave.hex`) |
| Stage 1 | `sdf.complexMul18` twiddle ROM | 1 | Radix-2² SDF FFT twiddle ROM |
| Stage 2 | `spurMem.mem` | 2 | Persistent CW spur mask & bin tracking table |
| Stage 3 | `ringMem.mem` | 32 | 16,384 × 32-bit complex I/Q ring buffer (`full_16k`) |
| Stage 3 | `trigMem.mem` | 2 | Trigger descriptor FIFO queue |
| Stage 4 | `ncoRom.rom` | 1 | Quarter-wave demodulator NCO ROM (`nco_qwave.hex`) |
| Stage 4 | `rDelayMem.mem` | 1 | Pass-1→Pass-2 matched-filter delay buffer |
| Stage 5a | `mMem.mem` | 3 | 2-pass demodulated sample magnitude/LLR buffer |
| Stage 5a | `icaoCacheMem.mem` | 1 | 2-way set-associative ICAO address cache |
| Stage 5b | `corrector.rom0` + `corrector.rom1` (6 + 6) | 12 | Dual-table Cuckoo 2-bit CRC-24 syndrome ROM (`cuckoo_t0/t1.hex`) |
| Stage 6a | `fifoMem.mem` | 1 | Output 256-bit decoded frame AXI-Stream FIFO |
| **Total** | | **90** | **1,620 kbit EBR allocated (matches 89..91 canary budget)** |

### 3.2 DSP Multipliers (`MULT18X18D`: 30 / 156 = 19.23%)

| Stage | Sub-block | `MULT18X18D` | Purpose |
| :--- | :--- | ---: | :--- |
| Stage 1 | `preMul` (`ComplexMul18`) | 4 | Input fractional-bin pre-twiddle complex mixer |
| Stage 1 | `sdf.complexMul18` + `sdf.complexMul18_1` | 8 | Two Radix-2² 128-pt SDF FFT complex twiddle multipliers |
| Stage 1 | 7-tap combiner (`accRe/Im A/B/C`, `mulVI_0/2`) | 12 | 7-tap fractional-bin Kaiser windowing & magnitude squaring |
| Stage 2 | `mulRe` + `mulIm` | 2 | Parabolic peak bias interpolation & threshold scaling |
| Stage 4 | `mixer` (`ComplexMul18`) | 4 | Coherent baseband NCO derotation mixer |
| **Total** | | **30** | **100% DSP-mapped (`0` unmapped `$mul`, matches 30..32 budget)** |

### 3.3 Distributed RAM (`TRELLIS_DPR16X4`: 212 = 848 RAM LUTs + 424 RAMW LUTs)

| Stage | Instance | `TRELLIS_DPR16X4` | Purpose |
| :--- | :--- | ---: | :--- |
| Stage 1 | `sdf.bf32` (18) + `sdf.bf64` (36) | 54 | SDF FFT stages 32-sample and 64-sample delay FIFOs |
| Stage 2 | `histMem` | 24 | Noise-floor median histogram RAM |
| Stage 5a | `candQueueMem` (54), `dupMem` (40), `phaseStateMem` (40) | 134 | Preamble candidate queue, duplicate suppressor, phase state |
| **Total** | | **212** | |

---

## 4. Static Timing Analysis (`LFE5U-85F-6BG381C`, `-6` Speed Grade)

Pinned deterministic `nextpnr-ecp5` configuration in `fpga/boards/ulx3s_85f/adsb_ulx3s_85f.core`:
`--85k --package CABGA381 --speed 6 --freq 128 --router router2 --tmg-ripup --router2-alt-weights --placer-heap-timingweight 60 --placer-heap-critexp 3 --seed 13 --pre-pack ecp5_pack_regs.py`

| Clock / Domain | Target Constraint | Achieved `fmax` / Max Delay | Setup Slack | Logic / Routing Split | Status |
| :--- | ---: | ---: | ---: | :--- | :---: |
| **`$glbnet$aclk`** (`posedge -> posedge`) | `128.008 MHz` (`7.812 ns`) | **`128.469 MHz` (`7.784 ns`)** | **`+0.028 ns`** | `2.33 ns` logic (29.9%) / `5.46 ns` routing (70.1%) | **PASS** |
| `<async>` -> `posedge $glbnet$aclk` | — | `5.416 ns` | — | `0.66 ns` logic / `4.76 ns` routing (`btn_pwrn` -> reset sync) | info |
| `posedge $glbnet$aclk` -> `<async>` | — | `3.777 ns` | — | `0.52 ns` logic / `3.25 ns` routing (`gn_out[2]`) | info |

- **Critical Path (`7.784 ns`, 25 hops):** `u_core.stage4Demod.ncoRom.rom.0.0` (`DP16KD OUTREG`) → `u_core.stage4Demod.romCN` 18-bit carry chain (`CCU2C`) → `u_core.stage4Demod.romCN_TRELLIS_FF_Q_17.DI`.
- **Slack Distribution:** Minimum slack `+28 ps`, with the vast majority of endpoints sitting at `+2.0 ns` to `+6.9 ns` positive slack (`0` failing endpoints, `0` warnings, `0` errors).
- **Overall Timing Improvement:** `20.81 MHz` initial baseline → **`128.47 MHz`** final closure (**6.17× speedup** across 17 optimization passes with 100% bit-exact preservation).
