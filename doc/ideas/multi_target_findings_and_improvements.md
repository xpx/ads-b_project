# Step 4 Summary — Multi-Target Findings & Structural Improvements

## Overview

Step 4 deployed the shared SpinalHDL `AdsbRxCore` onto a **Nuand bladeRF 1.0 x115** (`EP4CE115F23C8`, LMS6002D RFIC, Cypress FX3 USB 3.0) with a portable Verilog-2005 board shell (`fpga/boards/bladerf_x115/rtl/`), Dockerized Quartus Prime Lite 22.1std build (`docker/Dockerfile.quartus`), and host `libbladeRF`/Beast/SigMF CLI (`sw/bladerf_adsb/`).

- **Intel Cyclone IV E (`EP4CE115F23C8`):** `130.96 MHz` Slow 85°C (`+0.176 ns` setup, `+0.094 ns` hold across all 15 clocks), `39,730 / 114,480` LEs (35%), `294 / 432` M9Ks (68%), `60 / 532` 9-bit DSPs (11%, 0 DSPs in DDC).
- **Lattice ECP5 (`LFE5U-85F-6BG381C`) Regression:** `128.02 MHz` (`90` DP16KD, `30` MULT18X18D, `13,497` LUT4, `0` latches).

---

## Key Multi-Target Findings

1. **4-LUT Carry-Chain & Distributed-RAM Divergence (`ECP5` vs `Cyclone IV E`):**
   - **Carry chains:** 3-input 39-bit adders (`Stage1OverlappedFft`) and variable barrel-shift-add (`Stage5Decoder`) closed on ECP5 `-6` but broke on slower Cyclone IV E `-8` (`114.42 MHz`). Converting them to pure 2-input adder trees and 1-bit shift registers closed **+16–24 MHz** on Cyclone IV E *and* reduced ECP5 LUT4 count by 271.
   - **No MLAB / LUTRAM on Cyclone IV E:** Small scratchpads (`dupMem`, `phaseStateMem`, `histMem`, `bf64`) that infer zero-latency distributed `TRELLIS_DPR16X4` on ECP5 infer M9K blocks with high `t_co` on Cyclone IV E. Small `<= 8`-deep async-read memories needed `AUTO_RAM_RECOGNITION OFF` in QSF (`fpga/boards/bladerf_x115/quartus/adsb_more1090_qsf.tcl`), while `histMem` required a 3-stage scan pipeline (`fpga/core/core/Stage2PeakDetector.scala`) so neither M9K `t_co` (Cyclone IV) nor chained `CCU2C` add+compare (ECP5) became critical.
   - **Fixed Stage 1 Throughput Floor:** `Stage1OverlappedFft` takes `1,954` cycles/hop (`> 122.1 MHz` at 8 Msps), making `128.000 MHz` (`pace_div = 16`) the true architectural minimum across all targets.

2. **Vendor Tool & BSP Integration Pitfalls:**
   - **Single-clock vendor FIFO boundary:** Keeping vendor FIFOs (`fx3_gpif`) strictly on `fx3_pclk_pll` and centralizing all CDC (`lms_rx_clk <-> adsb_aclk <-> fx3_pclk`) inside portable Gray-coded shell FIFOs (`fpga/boards/bladerf_x115/rtl/adsb_async_fifo.v`) cleanly decoupled vendor constraints from the core and prevented clock-muxing hazards.
   - **Tool-specific quirks:** Quartus `.qip` rejects certain global/IO assignments (requiring a separate QSF Tcl script), and `nextpnr-ecp5` is sensitive to placement seeds (`--seed 29`) and post-pre-pack `TRELLIS_DPR16X4` fanout expansion (`phD5`).
   - **Upstream BSP assumptions must be verified in RTL:** Nuand `fx3_gpif` DMA blocks are `2048` words (SS) / `1024` words (HS) (not `512`/`256`), which directly shaped both the FPGA flusher (`fpga/boards/bladerf_x115/rtl/adsb_frame_packetizer.v`) and host SigMF padding (`sw/bladerf_adsb/sigmf_streamer.py`).

---

## Structural Improvements to Consider

1. **Extract a Shared Portable Shell Library (`targets/common/rtl/`):**
   - `adsb_async_fifo.v`, `adsb_hb_ddc2x.v`, and `adsb_frame_packetizer.v` currently live under `fpga/boards/bladerf_x115/rtl/`, even though they are 100% vendor-agnostic and directly reusable on future targets (e.g., Zynq/PlutoSDR, bladeRF 2.0 micro xA4/xA9, LimeSDR). Promoting them to a FuseSoC library core (`adsb:shell:common:0.1.0`) eliminates duplication.

2. **Split Host Transport from Protocol/CLI (`host/adsb_host/`):**
   - `sw/bladerf_adsb/protocol.py` (64-byte CRC-32 record parser, Beast/AVR TCP) and `sw/bladerf_adsb/sigmf_streamer.py` are transport-independent, while only `sw/bladerf_adsb/device.py` is `libbladeRF`-specific. Defining a small `AdsbDeviceTransport` abstract interface lets future boards (Ethernet/AXI-DMA/libiio) reuse the entire CLI, Beast server, and `--verify-golden` workflow.

3. **Standardize Target Report Gates & Unified CI Matrix:**
   - `fpga/fusesoc/check_ecp5_canary.py` and `fpga/boards/bladerf_x115/check_quartus_reports.py` follow the same pattern independently. A shared JSON schema + thin vendor parsers would allow one cross-target dashboard comparing LE/LUT, BRAM/M9K, DSP, and Fmax across ECP5, Cyclone IV/V, and Xilinx 7-series on every core RTL change.

4. **Harden Core Memory Attributes & ECP5 Fanout Margin:**
   - Annotate `<= 8`-deep async-read memories (`dupMem`, `phaseStateMem`) in SpinalHDL so Quartus/Vivado/Yosys consistently map them to FFs/LUTRAM without per-board QSF overrides.
   - Replicate `phD5` (`Stage5Decoder`) in RTL (or limit `phaseStateMem` address fanout) to give `nextpnr-ecp5` wider seed-independent margin above `128 MHz` instead of relying on a tuned seed (`--seed 29`).

5. **Pin Nuand `bladeRF` BSP Commit SHA in `fpga/boards/bladerf_x115/build_bladerf_x115.sh`:**
   - `build_bladerf_x115.sh` currently clones `--depth 1` of `Nuand/bladeRF` HEAD; pinning a tested commit SHA ensures reproducible `.rbf` builds if upstream changes `bladerf.tcl` or `fx3_gpif`.
