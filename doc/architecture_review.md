# Architecture Review & Design Decision Log

This document records the consolidated findings of a four-way specialist technical review (**DSP/Algorithm**, **FPGA Microarchitecture**, **SpinalHDL & Multi-Vendor Tool Flow**, and **RF/SDR Systems**) conducted prior to RTL implementation, documenting all corrected flaws, resolved design trade-offs, rejected alternatives, and remaining open risks.

---

## 1. Executive Verdict & Locked v1 Scope

The multi-vendor FPGA architecture is **technically sound and ready for bit-accurate Python modeling followed by SpinalHDL RTL implementation**, with **all critical algorithmic, BRAM, timing, synthesis, and RF gaps now resolved** across [adsb_receiver_research.md](adsb_receiver_research.md), [fpga_architecture.md](fpga_architecture.md), and [tool_flow.md](tool_flow.md).

- **v1 FPGA Baseline Scope (Locked):**
  - Single-channel 8 Msps coherent Mode-S Extended Squitter (**DF17/DF18**) receiver core (`Stages 0–6a`), clocked at a universal **`128 MHz` (`16× f_s`)** baseline (160–200 MHz optional).
  - Stage 0 gated digital DC blocker + 2× sub-bin 896-pt overlapped FFT (`14×` zero-bubble 128-pt SDF + 8-bank `2048×36` natural-order ring + conjugate/anti-conjugate 7-tap combine).
  - Mode-S ±1.1 MHz band mask + per-bin persistent CW spur blanker + CLZ-histogram OS-CFAR + bias-corrected parabolic frequency estimator.
  - Safe `16k×32` (`8k×64` packed) ring buffer with monotonic sample counter and stale-age drop guard.
  - 2-pass Stage 4 (`1,160` samples, centered `[128..1023]` phase sync, 0-DSP CORDIC `atan2`, NCO `-θ̂` phase injection, multiplier-free Manchester MF).
  - Overlapped 1-bit incremental sliding CRC-24 + compile-time selectable **`CrcCorrector`** (default: **6-BRAM36 2-slot Soft-Gated Cuckoo ROM**; optional: **Dual-Lookup Soft Chase-2/3**).
  - Primary bring-up anchor: **SpinalHDL (`./millw`) → FuseSoC → Verilator + Python `cocotb` / C++ harness**, **Lattice `LFE5U-85F` (`Yosys + nextpnr-ecp5` @ 128 MHz)** as CI canary, and **Zynq-7020 (`AntSDR E200` / `PYNQ-Z2`)** + **Cyclone V (`DE0-Nano-SoC` / `bladeRF 2.0`)** as primary hardware targets.
- **v2 / Hybrid ARM Extensions (Deferred):** Successive Interference Cancellation (SIC), 2-antenna coherent MRC/beamforming (2R2T AntSDR/bladeRF 2.0), 16-phase half-sample refinement, and optional non-coherent / DF11–DF21 fallback.

---

## 2. Critical Bugs Caught & Resolved

| # | Area | Flaw Found in Initial Drafts | Verified Fix Applied |
| :-: | :--- | :--- | :--- |
| **1** | **DSP (Stage 1)** | 7-tap combine assumed conjugate symmetry $W_7^{(7-b)r}=(W_7^{br})^*$ for all bins; **corrupts all 7 half-integer (odd $p$) sub-bins**, which have **anti-conjugate symmetry** $W_{14}^{(7-b)p} = -(W_{14}^{bp})^*$. | Added 1-bit `p[0]` sign control $s_p=(-1)^p$ to pre-adders (`A ± s_p C`); preserves 12 real mults/bin with exact equivalence to 1,792-pt ZP FFT. |
| **2** | **FPGA (Stage 1→2)** | 128-pt DIF SDF outputs bit-reversed $q$ interleaved across 14 passes, breaking streaming parabolic interpolation (`P[k-1], P[k], P[k+1]`) and causing R/W port conflicts on 7 banks. | Upgraded to **8-bank `2048×36` SDP ring** (`readUnderWrite = dontCare`): writes Bank `m mod 8` at natural address `14*bitrev7(q)+p` while reading the other 7 banks sequentially `0..1791`. Eliminates Stage 2 Mag² BRAM and port conflicts. |
| **3** | **DSP / FPGA (Stage 2)** | Raw 1D max across all 8 MHz bins lets Mode-A/C (±3 MHz), DME pulses, and persistent CW/LO spurs blind weak Mode-S bursts; raw $|X|^2$ parabolic interp had up to ~350 Hz bias (and >2 kHz failure at 1×); central-bin trimmed mean was biased by bursts. | Restricted 1D search to **Mode-S ±1.1 MHz** (shifted by `-f_LO_off`), added **per-bin CW spur tracker (`2048×18`)**, replaced trimmed mean with **CLZ-histogram OS-CFAR + slow temporal tracker**, and added `|X|` / 32-entry LUT parabolic bias correction. |
| **4** | **DSP / FPGA (Stage 4)** | Single-pass ~1,200-cycle Stage 4 violated causality (cannot rotate by $-\hat{\theta}$ before accumulating 896 samples); accumulating 1,152 samples diluted phase SNR by 1.09 dB and admitted preamble phase jumps; 1,152 samples truncated phases 1–7 to 31 offsets. | Redesigned to **2-pass Ring Buffer re-read (`~2,338` cycles) over 1,160 samples**: Pass 1 accumulates centered `[128..1023]` → CLZ + 0-DSP CORDIC `atan2` → Pass 2 injects `phi_0 = -θ̂_mid` into the same NCO (saving 3–4 DSPs & 2 BRAM36). |
| **5** | **FPGA / DSP (Stage 5)** | Naive 112-bit CRC-24 XOR tree risked timing closure and ignored Stage 4 latency; `2×8K×27` Cuckoo ROM wasted 12 BRAM36 and had ~0.6% raw DF17/18 FPR; single-port 1-bit soft ROM took 40 µs (>32 µs trigger period). | Switched to **1-bit incremental sliding CRC-24** overlapped with Stage 4 Pass 2 (`~2,365` total cycles = 18.5 µs @ 128 MHz) + **2-slot-bucket Cuckoo ROM (`2×2K×54` = 6 BRAM36, 77.2% load)** with **soft-magnitude gating** (~50× lower FPR at 1-cycle latency). |
| **6** | **DSP / SpinalHDL (Width)** | "18–20-bit" FFT datapath contradicted the `≤18×18` cross-vendor DSP rule (19-bit pre-add/butterfly outputs double DSP count on ECP5, Cyclone IV/V, PolarFire and bloat BRAM by 25–50%). | Standardized strictly on **`≤18`-bit signed multiplier operands** (`Q2.16` 18-bit SDF with convergent `÷2` on 6 stages + convergent `(A±s_p C)>>>1` pre-add + 4-mult complex multiplies + symmetric saturation; <0.01 dB NF loss). |
| **7** | **SpinalHDL (ROM & Reset)** | Global `inlineRom = true` blows up Yosys on large Cuckoo ROMs into LUTs; default `initBigInt` emits fragile hierarchical `.bin` paths; putting reset on DSP/BRAM/SDF-delay regs breaks register packing across vendors; missing `globalPrefix` causes name collisions. | Set `inlineRom = false`, `globalPrefix = "adsb_"`, `ResetKind.SYNC` (`aresetn`) for control + **reset-free datapaths** (DSP/BRAM `DO_REG`/SDF delays), and deterministic `$readmemh` `.hex` leaf BlackBox tracked via FuseSoC `copyto`. |
| **8** | **RF / Sensitivity** | Conflated **~63 dB·Hz FFT detection** with **~66–70 dB·Hz decoding**; omitted $C/N_0$ convention steps; ambiguously allowed SAW-before-LNA (-2.5 dB NF); claimed +0 dBm / -105 dBm coexist unclipped in 12-bit ADCs; omitted MGC and AD936x BB DC tracking disable; falsely attributed 1GbE to ADALM-Pluto. | Separated detection vs. decode thresholds and 3 dB $C/N_0$ definitions; quantified 4 Filter/LNA topologies; added AD9361 `+2.5 dBm` damage warning, fixed MGC (~$-55\text{ dBFS}$), +500 kHz LO offset + disabled BB DC tracking, and fixed PlutoSDR/AntSDR/LimeSDR specs. |
| **9** | **FPGA Timing & Sizing** | Assumed 160 MHz on ECP5 `-6` (`nextpnr-ecp5`), underestimated Stage 1/3 BRAM (`15` for `16k×32` is impossible; `24 BRAM36` floor with 2× FFT is impossible), overestimated DSPs (`36–50` vs. `30–32`), and understated 1× scalloping loss (`3.92 dB`, not `1–2 dB`). | Adopted **128 MHz universal baseline**; published exact 5-vendor aspect-ratio BRAM/DSP table (upgrading `DE0-Nano-SoC` and `bladeRF 2.0 xA4` to full on-chip fits); corrected BRAM-Opt floors to `33–40 BRAM36`; documented 256 Mbps standalone board ingress constraints. |

---

## 3. Key Trade-Off Decisions & Rejected Alternatives

| Decision Area | Chosen Approach | Rejected Alternative | Rationale |
| :--- | :--- | :--- | :--- |
| **FFT History Banking** | **8-bank `2048×36` SDP (`dontCare`)** | 6-bank `READ_FIRST` + Stage 2 Mag² BRAM | `READ_FIRST` breaks portable BRAM inference across Yosys/Quartus/Vivado; 8-bank natural-order writing eliminates both port conflicts and Stage 2's Mag² spectrum buffer at near-identical BRAM cost. |
| **FFT Internal Precision** | **18-bit `Q2.16` with convergent `÷64` scaling** | 24-bit unscaled SDF (Xilinx DSP48E1 only) | Unscaled 24-bit doubles DSP usage on ECP5/Cyclone/PolarFire. Convergent `÷2` on 6 stages preserves `<0.01 dB` NF loss at `-55 dBFS` thermal noise while keeping all operands `≤18×18`. |
| **Complex Multiplier** | **Standard 4-mult (`≤18×18`)** | Gauss 3-mult | Gauss pre-add `(ar + ai)` grows to 19 bits, breaking single-DSP inference on non-Xilinx fabrics; total core DSP usage is already only 30–32 multipliers. |
| **Stage 5 CRC-24** | **2-slot Soft-Gated Cuckoo (`2×2K×54`, 6 BRAM36)** *(selectable trait w/ Dual-Lookup Soft Chase-2/3)* | Hard `2×8K×27` Cuckoo (12 BRAM36) or single-port Soft 1-bit ROM | 2-slot Cuckoo halves BRAM while keeping 1-cycle lookup (18.5 µs total Stage 4+5, zero backlog); soft gating cuts 2-bit FPR ~50×. Single-port 1-bit Chase takes 40 µs (>32 µs trigger period) without dual-porting. |
| **2× vs. 1× FFT Spacing** | **Always keep 2× sub-bin spacing** | Drop to 1× to save 8 BRAM36 | 1× incurs **3.92 dB** worst-case scalloping loss (+3.01 dB over 2×) and breaks standard parabolic interpolation. |
| **Zero-IF DC Mitigation** | **Stage 0 gated DC blocker + Stage 2 notch + +500 kHz LO offset** | Relying solely on 1090.5 MHz LO offset or AD936x BB DC tracker | +500 kHz still lies inside legal ICAO ±1 MHz carrier bounds, and AD936x active BB DC tracking notches out the residual carrier; combining both covers all Zero-IF SDRs cleanly. |
| **Board Shell Tooling** | **Native Vivado Tcl / Qsys Tcl + minimal ECP5 Verilog shell** via FuseSoC + `./millw` | LiteX everywhere + committed `rtl/generated/` | LiteX fights ADI/PYNQ/Qsys SoC drivers and bloats the ECP5 CI canary; FuseSoC `spinal_gen.py` eliminates stale generated Verilog. |
| **Universal Clock Target** | **`128 MHz` (`16× f_s`)** baseline | `160–200 MHz` mandatory | `128 MHz` closes reliably on `LFE5U-85F-6` (`nextpnr-ecp5`) and Cyclone IV C8 while leaving 104 cycles/hop FFT slack and 42% Stage 4+5 slack. |

---

## 4. Cross-Document Consistency Audit Checklist

All 12 cross-document discrepancies identified during the review have been resolved:

- [x] **Sensitivity threshold & $C/N_0$ convention** aligned (`~63 dB·Hz` detection vs. `~66–70 dB·Hz` decode) across `adsb_receiver_research.md` and `tool_flow.md`.
- [x] **DSP operand width** unified at `≤18`-bit signed across `fpga_architecture.md` and `tool_flow.md`.
- [x] **Repository paths** (`hw/spinal/`, `.gitignore`'d `rtl/generated/`, `targets/fusesoc/generators/spinal_gen.py`, `sim/`) unified throughout `tool_flow.md`.
- [x] **AntSDR E200/E310** added consistently to `adsb_receiver_research.md`, `fpga_architecture.md`, and `tool_flow.md` (with `XC7Z020` vs. `7010` clone warning).
- [x] **ADALM-Pluto** corrected (no native 1GbE; requires Maia-SDR-style stripped TX-less ADI HDL + 8k/DDR3 ring at 128–160 MHz).
- [x] **Airspy Mini** passband nuance (±50 kHz clean vs. slight edge roll-off at ICAO ±1 MHz) corrected.
- [x] **12-bit ADC alignment & clipping tests** added to `fpga_architecture.md` and `tool_flow.md` verification criteria.
- [x] **Stage 6a (portable frame serializer) vs. Stage 6b (vendor shell)** boundary unified across `fpga_architecture.md` and `tool_flow.md`.
- [x] **Hybrid SoC vendor shell / ADI HDL overhead** explicitly itemized in `fpga_architecture.md` §5.
- [x] **DE0-Nano-SoC & bladeRF 2.0 xA4** updated to reflect audited `8.3–14k` LUT / `156–160` M10K totals.
- [x] **v1 FPGA baseline vs. v2 extensions** (Soft-Gated 2-slot Cuckoo & Soft Chase vs. SIC/MRC) aligned across all three documents.
- [x] **LimeSDR Mini 2.0** corrected to **72** `18×18` DSPs (from 70).

---

## 5. Remaining Open Risks (To Validate in Bit-True Modeling & Bring-Up)

1. **ADC-Clipped Strong Bursts & Harmonic Spurs:** Verify in `sim/golden_model/` and `cocotb` that hard-clipped 12-bit nearby aircraft (`-3 dBFS` → clipped) do not trigger false detections in adjacent frequency bins or corrupt residual-carrier phase estimation when symmetric saturation is active.
2. **Short Broadband DME / Mode-A/C Bursts:** A 12 µs DME pulse pair bypasses slow per-bin CW spur blanking. Evaluate adding a **temporal persistence filter** in Stage 2 (requiring a candidate peak to span $\ge 3\text{–}5$ consecutive 16 µs hops, since a true 112 µs ADS-B payload produces a ~13-hop triangular temporal ridge).
3. **Intra-Message Phase Drift / Chirp on Legacy Transponders:** Benchmark on real USRP / AntSDR captures whether centered-896 single-phase extraction is sufficient for all real-world transponders or whether 2-half $(Z_1, Z_2)$ residual frequency polishing ($\widehat{\delta f} = \frac{1}{\pi T_{\text{msg}}}\arg(Z_2 Z_1^*)$) recovers additional marginal messages.
4. **Soft-Magnitude Threshold ($T_{\text{soft}}$) Calibration:** Verify in Monte Carlo sweeps across $C/N_0 = 63\text{–}85\text{ dB}\cdot\text{Hz}$ that normalizing $T_{\text{soft}}$ against the candidate's own median $|m_i|$ (or residual carrier amplitude) delivers the full ~50× FPR reduction without rejecting true weak 2-bit-corrected frames.
5. **Dual-Clock / Non-Power-of-2 Crystal Plumbing on Specific Boards:** Verify exact PLL divider ratios on physical targets (e.g., ULX3S 25 MHz → 640 MHz VCO → 128 MHz / 8 MHz; AntSDR/bladeRF 40 MHz / 38.4 MHz AD936x reference clocks → exact 128 MHz or 160 MHz fabric clock).
