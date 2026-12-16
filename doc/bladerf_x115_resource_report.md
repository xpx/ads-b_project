# Target Resource Usage & Timing Report — Altera/Intel Cyclone IV E `EP4CE115F23C8` (Nuand bladeRF 1.0 x115)

- **Target Device:** Altera/Intel Cyclone IV E `EP4CE115F23C8` (`-8` speed grade)
- **Board / Top Module:** Nuand bladeRF 1.0 x115 (`bladerf` revision `adsb_more1090` wrapping `adsb_bladerf_x115_shell` and unmodified vendor-agnostic `AdsbRxCore`)
- **Profile:** `full_16k` (16,384-sample complex ring buffer, full 1090 MHz ADS-B receiver pipeline Stages 0–6a + AXI4-Lite CSRs + 3-mode FX3/LMS6002D shell)
- **Toolchain:** Dockerized Quartus Prime Lite `22.1std.0 Build 915 SC Lite Edition` (`adsb-quartus-lite:22.1std`), SpinalHDL `1.14.1`
- **Gate Status:** **PASS** (`check_quartus_reports.py`, all 15 clocks closed across Slow 85°C, Slow 0°C, and Fast 0°C corners, `0` unconstrained paths, `0.000 ns` design-wide TNS)
- **Bitstream:** `build/bladerf_x115/out/adsb_more1090x115.rbf` — `3,571,462` bytes (`3.41 MiB`, SHA-256 `1c2fc0a5e04eaf1a574a3b0a0bbe597d79da6526cdf310234e71336cc299fc0c`), hardware-verified on physical bladeRF 1.0 x115

---

## 1. Device Utilization Summary (`EP4CE115F23C8`)

Post-fit metrics extracted from `adsb_more1090x115.fit.summary`, `adsb_more1090x115.fit.rpt`, and `adsb_more1090x115.sta.rpt`:

| Resource / Primitive | Used | Available (`x115`) | Utilization | Report Gate | Status |
| :--- | ---: | ---: | ---: | :--- | :---: |
| **Total Logic Elements (LEs)** | **39,714** | 114,480 | **34.69%** | `<= 80,000` | **PASS** |
| ↳ Combinational functions | 31,099 | 114,480 | 27.17% | info | — |
| ↳ Dedicated logic registers | 28,190 | 114,480 | 24.62% | info | — |
| ↳ Total registers (incl. 99 I/O) | 28,289 | 115,813 | 24.43% | info | — |
| ↳ LABs partially/completely used | 3,239 | 7,155 | 45.27% | info | — |
| **`M9K` Block RAMs (9 kbit)** | **294** | 432 | **68.06%** | `180..340` | **PASS** |
| ↳ Total block memory bits (logical) | 2,115,820 | 3,981,312 | 53.14% | info | — |
| ↳ Implementation memory bits | 2,709,504 | 3,981,312 | 68.06% | info | — |
| **Embedded Multiplier 9-bit Elements** | **60** *(30 × 18×18)* | 532 | **11.28%** | `60..120` | **PASS** |
| **`ALTPLL` (PLLs)** | **3** | 4 | **75.00%** | `3..4` | **PASS** |
| **Global Clock Networks** | **13** | 20 | **65.00%** | info | — |
| **User I/O Pins** | **139** | 281 | **49.47%** | info | — |
| **Average / Peak Interconnect Usage** | `12.9%` / `28.2%` | 100% | — | info | — |
| **`.rbf` Bitstream Size** | **3,571,462 B** | — | — | `>= 1,000,000 B` | **PASS** |

---

## 2. Hierarchical Resource Breakdown

Exact post-fit entity utilization from `adsb_more1090x115.fit.rpt` (top-level `bladerf` = Nuand BSP + `adsb_bladerf_x115_shell` + `AdsbRxCore`):

| Hierarchy / Pipeline Stage | Total LEs | Dedicated Regs | Memory Bits | `M9K` | `9-bit DSP` | Notes |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| **`AdsbRxCore` (`u_core`)** | **28,403** | **21,391** | **1,531,116** | **219** | **60** | Vendor-agnostic core (`full_16k`) |
| ↳ `AdsbCsrSlave` (AXI4-Lite CSRs) | 829 | 608 | 0 | 0 | 0 | Control/status registers |
| ↳ **Stage 0:** `Stage0DcBlocker` | 1,162 | 780 | 0 | 0 | 0 | DC removal |
| ↳ **Stage 1:** `Stage1OverlappedFft` | 7,925 | 5,985 | 617,096 | 84 | 48 | 128-pt SDF FFT + 8 banks + 7-tap combine |
| ↳ **Stage 2:** `Stage2PeakDetector` | 6,383 | 4,091 | 36,224 | 6 | 4 | OS-CFAR + spur mask + parabolic est. |
| ↳ **Stage 3:** `Stage3RingBuffer` | 1,012 | 936 | 528,192 | 66 | 0 | 16,384 × 32b ring buffer + trigger FIFO |
| ↳ **Stage 4:** `Stage4Demod` | 2,485 | 1,482 | 55,516 | 8 | 8 | 2-pass coherent demod + CORDIC |
| ↳ **Stage 5:** `Stage5Decoder` | 7,987 | 6,895 | 285,640 | 54 | 0 | Preamble + Viterbi + 2-slot Cuckoo CRC |
| ↳ **Stage 6a:** `Stage6aFrameSerializer` | 682 | 599 | 8,448 | 1 | 0 | 256-bit AXI-Stream frame serializer |
| ↳ Core Top-Level Glue | 26 | 15 | 0 | 0 | 0 | Inter-stage wiring |
| **`adsb_bladerf_x115_shell` (excl. core)** | **4,727** | **2,626** | **49,152** | **6** | **0** | Board-specific ADS-B shell |
| ↳ `adsb_hb_ddc2x` (`u_ddc`) | 1,713 | 672 | 0 | 0 | 0 | 2× half-band DDC + `0/+fs/4/-fs/4` mixer |
| ↳ `adsb_frame_packetizer` (`u_pkt`) | 1,364 | 843 | 0 | 0 | 0 | 16-word CRC-32 USB packetizer + HB |
| ↳ `adsb_csr_mailbox` (`u_csr_mb`) | 663 | 380 | 0 | 0 | 0 | 80 MHz ↔ 128 MHz `xb_gpio` CSR bridge |
| ↳ `adsb_async_fifo` ×3 (`rf`/`tx`/`rx`) | 368 | 270 | 49,152 | 6 | 0 | 512 × 32b dual-clock CDC FIFOs |
| ↳ Shell Top Glue / Reset / Pacer | 678 | 461 | 0 | 0 | 0 | Mode FSM, 8.000 Msps SigMF pacer |
| **Nuand `bladeRF` BSP (excl. shell)** | **6,600** | **4,171** | **535,552** | **69** | **0** | Unmodified stock `libbladeRF` compat |
| ↳ `nios_system` (Nios II/e + SPI + GPIO) | 5,637 | 3,456 | 142,336 | 21 | 0 | Stock bladeRF control CPU |
| ↳ `U_tx_sample_fifo` (FX3 TX DMA) | 235 | 184 | 262,144 | 32 | 0 | Mode 2 SigMF ingress FIFO |
| ↳ `U_rx_sample_fifo` (FX3 RX DMA) | 207 | 172 | 131,072 | 16 | 0 | Mode 0/1/2 egress FIFO |
| ↳ `fx3_gpif`, `lms6002d`, `sld_hub`, syncs | 521 | 359 | 0 | 0 | 0 | FX3 100 MHz GPIF + LMS6002D I/F |
| **Total (`bladerf` Top-Level)** | **39,730** | **28,188** | **2,115,820** | **294** | **60** | **34.7% LE, 68.1% M9K, 11.3% DSP** |

---

## 3. M9K Block RAM Inventory & Variance Accounting

Because Cyclone IV E uses 9 kbit `M9K` blocks (half the capacity of ECP5 `DP16KD` / Xilinx `RAMB18E1`) and has **no MLAB / LUTRAM distributed memory**, `AdsbRxCore` maps to **219 M9Ks** compared to the `90 DP16KD` (`180` 9 kbit-equivalent blocks) baseline in [fpga_architecture.md](fpga_architecture.md) and [ecp5_ulx3s_85f_resource_report.md](ecp5_ulx3s_85f_resource_report.md):

| Variance Contributor | Delta (`M9K`) | Exact Source in `adsb_more1090x115.fit.rpt` |
| :--- | ---: | :--- |
| Theoretical `AdsbRxCore` baseline (`90 × 2`) | `180` | Equivalent 9 kbit capacity of `90 DP16KD` on ECP5 |
| **`altshift_taps` shift-register promotion** | **`+21`** | Stage 1 SDF `bf16/8/4` (`3`) + Stage 1 `cPipe`/`taps` (`4`) + Stage 4 `pipeP2` (`2`) + Stage 5 `corrector`/`stBoot` (`12`) |
| **No MLAB / LUTRAM on Cyclone IV E** | **`+9`** | `bf64` (`1`), `bf32` (`1`), `histMem` (`1`), Stage 5 `candQueueMem`/`dupMem`/`phaseStateMem` (`6`) |
| **M9K aspect-ratio & ROM port duplication** | **`+9`** *(net)* | `banks_0..7` `2048×36` → `9 M9K/bank` (`+8`), `corrector.rom0/1` (`+4`), `ncoRom` dual-ROM (`+2`), `spurMem` (`+1`), offset by `-6` on small/packed 1-M9K memories (`pingPongMem`, `preRom`, `trigMem`, `fifoMem`, packed SDF ROM) |
| **`AdsbRxCore` Subtotal** | **`219`** | Exact match to `AdsbRxCore:u_core` (`219 M9Ks`) |
| `adsb_bladerf_x115_shell` CDC FIFOs | `+6` | `u_fifo_rf` (`2`), `u_fifo_tx` (`2`), `u_fifo_rx` (`2`) |
| Nuand `bladeRF` BSP (`nios_system` + FX3 FIFOs) | `+69` | `nios_system` (`21`), `U_rx_sample_fifo` (`16`), `U_tx_sample_fifo` (`32`) |
| **Grand Total (`EP4CE115F23C8`)** | **`294 / 432`** | **68.06% utilization (`138` M9Ks remaining)** |

---

## 4. Multi-Corner Static Timing Analysis (`EP4CE115F23C8`)

All **15 clocks** (base, generated, and virtual) are constrained with **0 unconstrained paths** and **0.000 ns TNS** across all three Cyclone IV E timing corners (**Slow 1200mV 85°C**, **Slow 1200mV 0°C**, and **Fast 1200mV 0°C**):

| Clock Domain | Target Freq | Slow 85°C `Fmax` | Slow 0°C `Fmax` | Worst Setup Slack | Worst Hold Slack | Worst Recovery | Worst Removal | Status |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| **`U_adsb_pll` (`aclk`, ADS-B Core)** | **`128.0 MHz`** | **`134.30 MHz`** | **`144.72 MHz`** | **`+0.366 ns`** | **`+0.134 ns`** | `+2.905 ns` | `+1.211 ns` | **PASS** |
| `U_fx3_pll` (`fx3_pclk`, USB 3.0 GPIF) | `100.0 MHz` | `103.21 MHz` | `115.43 MHz` | `+0.311 ns` | `+0.180 ns` | `+2.370 ns` | `+0.477 ns` | **PASS** |
| `fx3_virtual` (FX3 I/O) | `100.0 MHz` | — | — | `+0.750 ns` | `+3.276 ns` | — | — | **PASS** |
| `U_pll` (`nios_clk`, Nios II / CSR) | `80.0 MHz` | `83.13 MHz` | `91.69 MHz` | `+0.469 ns` | `+0.139 ns` | `+5.514 ns` | `+1.579 ns` | **PASS** |
| `c4_clock` (38.4 MHz VCTCXO) | `38.4 MHz` | `97.78 MHz` | `108.73 MHz` | `+15.814 ns` | `+0.182 ns` | `+22.796 ns` | `+0.549 ns` | **PASS** |
| `lms_rx_clock_out` (LMS6002D RX) | `32.0 MHz` | `60.85 MHz` | `66.05 MHz` | `+14.817 ns` | `+0.174 ns` | `+24.151 ns` | `+0.734 ns` | **PASS** |
| `lms_sclk_pin` (LMS SPI) | `20.0 MHz` | — | — | `+22.802 ns` | `+0.747 ns` | — | — | **PASS** |
| `ref_vctcxo_tune` | `10.0 MHz` | `142.07 MHz` | `155.64 MHz` | `+92.961 ns` | `+0.192 ns` | `+97.689 ns` | `+0.484 ns` | **PASS** |
| `altera_reserved_tck` (JTAG) | `10.0 MHz` | `13.84 MHz` | `14.18 MHz` | `+13.865 ns` | `+0.182 ns` | `+46.616 ns` | `+0.488 ns` | **PASS** |
| **Design-Wide Worst / TNS** | — | — | — | **`+0.311 ns` / `0.0`** | **`+0.134 ns` / `0.0`** | **`+2.370 ns` / `0.0`** | **`+0.477 ns` / `0.0`** | **PASS** |

- **PLL Budget (`3 / 4` used):** `U_pll` (`38.4 MHz × 25 / 12 = 80.0 MHz`), `U_fx3_pll` (`100.0 MHz`, `-18°` phase shift), and `U_adsb_pll` (`38.4 MHz × 10 / 3 = 128.0 MHz`).

---

## 5. Tier-3 RTL Parity & Live Hardware Bring-Up Results

### 5.1 Tier-3 `-O3` C++ Verilator Parity (Post-`ddd751e` RTL)
- **Sensitivity Curve (`C_avg/N0 = 63..74 dB-Hz`, 200 frames/pt):**
  - 50% decode knee: `Float = 66.32`, `PyGM = 66.39`, **`RTL = 66.39 dB-Hz`** (`RTL - PyGM = +0.000 dB`, `RTL - Float = +0.068 dB`).
  - 90% decode knee: `Float = 67.73`, `PyGM = 67.81`, **`RTL = 67.81 dB-Hz`** (`RTL - PyGM = +0.000 dB`, `RTL - Float = +0.082 dB`).
- **1.0 s Pure AWGN Audit (`8,000,000` samples):** `89` triggers, `0` false positives (`0/1-bit`, `2-bit soft-gated`, and `2-bit soft+ICAO`).
- **20.0 s Madrid 1090 MHz SigMF (`160,000,000` samples):** `2,628` RTL frames vs `2,611` PyGM (`+0.65%`, `98.54%` unique payload match) and `2,622` Float (`+0.23%`, `95.61%` match), `0` drops/overruns.

### 5.2 Live Physical bladeRF 1.0 x115 Mode 2 HIL Verification (**PASS**)

Verified on physical **Nuand bladeRF 1.0 x115** (`board_name = bladerf1`, `serial = 0598185b4a8da93ff239fbf211f87a62`, `EP4CE115F23C8`, FX3 firmware `v2.6.0-git-09c82087`, `libbladeRF 2.6.1`, USB 2.0 `HIGH_SPEED`):

- **`adsb-bladerf selftest --bitstream build/bladerf_x115/out/adsb_more1090x115.rbf --skip-rf` (`passed: true`):**
  - **Stage 1 (`fpga_ids`):** Loaded `.rbf` cleanly; `SHELL_ID = 0x42524631`, `CORE_BUILD_ID = 0x41445342`, `pll_locked = true`.
  - **Stage 2 (`csr_loopback`):** `4/4` alternating-pattern R/W checks matched across Bank `0x01` (`shell_hb_period`) and Bank `0x00` (`core_lo_offset_q1_31`) across the 80 MHz ↔ 128 MHz `expansion_gpio` mailbox.
  - **Stage 3 (`sigmf_hil`):** Streamed `49,152` samples (`fpga_sigmf_samples_delta = 49,152`, `0` drops, `0` CRC-32 errors); decoded **`3/3` synthetic DF17 bursts** (`0 Hz`, `+250 kHz`, `-300 kHz`) **bit-exact** vs Python `AdsbRxGoldenModel` (**`max_freq_err_hz = 0.0 Hz`**, **`max_toa_err_ns = 0.0 ns`**).
  - **Stage 4 (`raw_iq_passthrough`):** Mode 0 raw LMS6002D IQ block readback **`8,192 / 8,192` bytes** non-stalled.
- **Full 20.0 s Real-World Madrid 1090 MHz Mode 2 HIL Replay (`--disable-dc-notch --compare-jsonl tests/datasets/madrid_1090/madrid_cuckoo_v1.jsonl`):**
  - **Streamed:** `160,022,528` samples (`611 MB`) continuously in **`21.02 s`** (real-time `8.000 Msps` @ `pace_div = 16`), **`83` heartbeats**, **`0` CRC-32 errors**.
  - **Decoded Frames:** **`2,619`** hardware frames vs `2,611` chunked Python golden (`+0.31%`) and `2,622` float ref (`-0.11%`).
  - **Parity vs `madrid_cuckoo_v1.jsonl`:** **`2,588` matched** (`99.12%` frame recall, `98.82%` frame precision, `98.73%` unique payload recall, `99.17%` unique payload precision).
  - **Estimation Accuracy on Physical Silicon:** **`toa_rms_ns = 0.015 ns`** (`p95/p99 = 0.002 ns`, 1 LSB of UQ48.16), **`freq_diff_p95_hz = 0.0 Hz`**, **`freq_diff_p99_hz = 0.0 Hz`**. *(A ~80 ms window around `t = 1.41–1.48 s` shows a uniform `-16.9 dB` C/N0 shift relative to the 1.0 s chunked reference JSONL because continuous 20 s hardware tracks the OS-CFAR noise floor without 1 s chunk resets; outside that window, C/N0 matches within `±0.5 dB`.)*
