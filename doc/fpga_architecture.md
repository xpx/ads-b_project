# FPGA Architecture & Sizing Study: High-Sensitivity ADS-B Receiver (`more1090`-Class)

This document specifies the microarchitecture, fixed-point scaling, and multi-vendor sizing for a `more1090`-class coherent, FFT-based high-sensitivity ADS-B receiver on an FPGA, accepting a **16-bit signed I/Q stream at 8 Msps** (`Q1.15`, with 12-bit/14-bit SDR ADCs MSB-aligned or sign-extended by documented convention) and outputting **decoded ADS-B frames (DF17/DF18 + TOA, frequency, and $C/N_0$)**.

---

## 1. Timing & Clocking Budget

At $f_s = 8\text{ Msps}$ ($125\text{ ns}$/sample), **`128 MHz` (`16× f_s`)** is the **universal portable baseline clock** across all target families (closing cleanly on Lattice ECP5 `-6` in `nextpnr-ecp5` and Cyclone IV E `-8`), while **`160–200 MHz`** is an optional higher-headroom tier for Xilinx 7-Series and Cyclone V `-6`:

| Parameter | At 128 MHz *(Universal Baseline)* | At 160 MHz | At 200 MHz |
| :--- | :---: | :---: | :---: |
| **Cycles per input sample (125 ns)** | 16 | 20 | 25 |
| **Cycles per 128-sample FFT hop (16 µs)** | 2,048 | 2,560 | 3,200 |
| **14× 128-pt SDF FFT feed (zero-bubble streaming)** | 1,792 | 1,792 | 1,792 |
| **Total hop completion (incl. ~152-cycle SDF fill/drain)** | **1,944** *(104 cycles slack)* | **1,944** *(616 slack)* | **1,944** *(1,256 slack)* |
| **Stage 4+5 overlapped decode latency (~2,365 cycles)** | **18.5 µs** *(vs. 32 µs min 1D peak period = 42% slack)* | **14.8 µs** *(54% slack)* | **11.8 µs** *(63% slack)* |

> **Mandatory Streaming Rule:** The 14 passes of the 128-point Radix-2² SDF FFT **must stream back-to-back with zero bubbles** between passes (draining between passes would take $14 \times 256 = 3,584$ cycles and miss real-time even at 200 MHz). A single time-shared 128-point SDF FFT engine handles the full 2× sub-bin overlapped spectrogram (1,792 bins/hop) at 128 MHz with 104 cycles of margin.

---

## 2. FPGA Pipeline Architecture

```mermaid
flowchart LR
    IQ["16-bit I/Q @ 8 Msps (AXI4-Stream)"] --> DC["Stage 0: Gated Digital DC Blocker"]
    DC --> SPLIT["Branch"]
    SPLIT --> FFT["Stage 1: Ping-Pong 256x32 + 128-pt SDF (14x) + 8-Bank 2048x36 Ring + 7-Tap Combine"]
    FFT --> DET["Stage 2: Mag2 + Mode-S Band/Spur Mask + OS-CFAR + Bias-Corrected Parabolic Freq"]
    SPLIT --> RING["Stage 3: 16k-Sample IQ Ring (8k x 64) + 64x72 Trigger FIFO"]
    DET --> RING
    RING --> MIX["Stage 4: 2-Pass NCO Mixer + Centered-896 CORDIC Phase + Manchester MF (1,160 samples)"]
    MIX --> DEC["Stage 5: Overlapped Sliding CRC-24 + 2-Slot Soft-Gated Cuckoo ROM + ICAO & TOA"]
    DEC --> OUT["Stage 6a: Portable 256-bit AXI4-Stream Frame Serializer"]
```

*(Vendor-specific clocking, reset bridges, CDC async FIFOs, and physical I/O—DMA/UART/SPI/Ethernet/RFIC—live in **Stage 6b**, outside the portable core.)*

### Stage-by-Stage Microarchitecture

0. **Stage 0 — Gated Digital DC Blocker (Zero-IF Protection)**
   - Tracks slow baseband DC offset only during quiet/near-noise-floor samples (gated off when $|I|+|Q|$ exceeds a low threshold so strong bursts at 0 Hz never kick the filter), preventing residual LO leakage from biasing carrier phase or blinding bin 0.

1. **Stage 1 — Continuous 896-Point Overlapped FFT Front-End (2× Sub-Bin)**
   - **Input Ping-Pong Buffer:** `256 × 32-bit` SDP (`0.5 BRAM36` / `1 M10K` / `1 EBR18`) captures the next 128 input samples at 8 Msps while the FFT reads the completed 128-sample block 14 times at 1 sample/cycle.
   - **Exact 2× Sub-Bin Decomposition ($N = 896 = 7 \times 128$, $p = 2r \in \{0..13\}$, $\Delta f = 4,464.29\text{ Hz}$):**
     $$X_{\text{ZP-1792}}[14q + p] = \sum_{b=0}^{6} W_{14}^{bp} \left( \sum_{n=0}^{127} x_{m-6+b}[n]\, W_{1792}^{np}\, W_{128}^{nq} \right)$$
     - **Pre-Twiddle Generator:** Phase accumulator $\phi = (\phi + p) \bmod 1792$ indexing a quarter-wave `512 × 18-bit` TDP ROM (`0.5 BRAM36`), avoiding a 2-BRAM flat table.
     - **128-pt Radix-2² SDF FFT:** Structured as **3× Radix-2² pairs + 1 trailing Radix-2** ($128 = 4^3 \times 2$), requiring only **2 full complex multipliers** ($W_{128}, W_{32}$) + **1 constant $W_8$ ($\frac{\sqrt{2}}{2}$) CSD shift-add** (0 DSPs). Delay lines (`127 × 36-bit`) have **no reset** so Vivado/Quartus infer `SRLC32E`/`ALTSHIFT_TAPS` (or 2–3 M9Ks on Cyclone IV E).
   - **8-Bank Natural-Order Ring (`8 × 2048 × 36-bit` SDP, `readUnderWrite = dontCare`):**
     - Uses **8 power-of-2 banks** (pipelined by 1 hop = 16 µs) instead of 7. During Hop $m$, the SDF writes only to Bank `m mod 8` at natural frequency address `wr_addr = 14 * bitrev7(q) + p`, **absorbing both bit-reversal and 14-way de-interleaving for free** with zero read/write port conflicts.
     - Simultaneously, the 7-tap combine reads the **other 7 completed banks** sequentially at `rd_addr = 0..1791`, routed through a 7-to-7 cyclic barrel rotator (~500 LUT6, 1 pipeline stage) so tap $b=0$ is always oldest (`m-6`) and $b=6$ is newest (`m`).
   - **Conjugate / Anti-Conjugate 7-Tap Combine (12 Real Multipliers/Bin):**
     - Because $W_{14}^{(7-b)p} = (-1)^p (W_{14}^{bp})^*$, even $p$ (integer bins) uses **conjugate symmetry** ($s_p = +1$) while odd $p$ (half-integer sub-bins) uses **anti-conjugate symmetry** ($s_p = -1$). Letting $Z_b = A + jB$, $Z_{7-b} = C + jD$, $W_{14}^{bp} = c - js$, and $s_p = (-1)^p$:
       $$Z_b W_{14}^{bp} + Z_{7-b} W_{14}^{(7-b)p} = \big[(A + s_p C)\,c + (B - s_p D)\,s\big] + j\big[(B + s_p D)\,c + (s_p C - A)\,s\big]$$
     - Applying convergent `(A ± s_p C) >>> 1` before the multipliers keeps all inputs strictly **≤18-bit signed**, fitting in **12 single-cycle `18×18` DSPs** across every vendor with zero drift.

2. **Stage 2 — Masked 1D Peak Detector, OS-CFAR Noise Floor & Fine Frequency**
   - Because the 8-bank ring feeds Stage 2 in strictly monotonic order `0..1791`, **no Stage 2 Mag² spectrum BRAM is needed** — parabolic interpolation operates directly on a 3-register shift pipeline (`P[k-1], P[k], P[k+1]`).
   - **Mode-S Band Mask + Persistent CW Spur Blanker:** Restricts the 1D peak search to the nominal Mode-S carrier band (**`1090 ± 1.1 MHz` shifted by `-f_LO_off`**, ~492 sub-bins) with a programmable ±2-bin DC notch and a **per-bin slow background tracker (`2048 × 18-bit` = 1 BRAM36)** that masks/whitens persistent CW spurs (>3–6 dB above global noise floor). This prevents Mode-A/C (±3 MHz), DME pulses, and LO/clock spurs from blinding weak ADS-B bursts.
   - **Burst-Immune OS-CFAR Noise Floor:** Uses a multiplier-free **32-bin CLZ (`log2`) histogram** to compute the median / 30th-percentile bin power over the flat passband ($|f| \le 3\text{ MHz}$), scaled by $1/\ln(2) \approx 1.4427$, smoothed by an asymmetric slow temporal tracker (~64–256 hops = 1–4 ms) so nearby bursts do not bias $N_0$.
   - **Bias-Corrected Parabolic Frequency Estimation:** Raw parabolic interpolation on linear $|X|^2$ at 2× spacing suffers up to ~350 Hz systematic underestimation bias. Either interpolate on $|X|$ (3-value fast `sqrt`) or apply a **32-entry bias-correction LUT** to raw $|X|^2$ $\hat{\delta}$ (clamped to $[-0.5, +0.5]$), reducing residual frequency bias to **< 45 Hz** (`< 0.005` full bins). *(Note: If a 1×-spacing variant is ever built, raw $|X|^2$ parabolic fails with >2 kHz error; complex Jacobsen interpolation $\text{Re}\!\left(\frac{X[k-1]-X[k+1]}{2X[k]-X[k-1]-X[k+1]}\right)$ is mandatory.)*

3. **Stage 3 — Elastic 16-bit I/Q Ring Buffer & Safe Trigger Queue**
   - **Ring Buffer:** `16,384 × 32-bit` (2.05 ms; packed as **`8,192 × 64-bit`** = 2 samples/word to cut Intel M10K from 64→52 and PolarFire LSRAM from 32→26; 16 BRAM36 on Xilinx).
   - **Trigger FIFO (`64 × 72-bit`, 1 BRAM36):** Queues `{start_sample_cnt, fine_freq, peak_power, noise_floor}`. Never backpressures Stages 1–2; on full, drops the incoming trigger and increments `stat_dropped_fifo_full`.
   - **Overwrite Safety Invariants:** A free-running 48-bit sample counter increments strictly on `s_axis_iq_tvalid && s_axis_iq_tready`. Before starting Stage 4 Pass 1, a pre-pop stale guard checks `(sample_cnt - trig.start_sample_cnt) >= (RING_DEPTH - 256)` and drops stale triggers in 1 cycle (`stat_dropped_stale`), plus a live Pass-2 overrun assertion (`stat_ring_overrun`).

4. **Stage 4 — 2-Pass Coherent Mixer, Centered Phase Sync & Manchester Matched Filter**
   - Reads **1,160 samples** per candidate (896 payload + full ±128 timing uncertainty + 8-sample margin for symmetric 32×8 = 256 offsets and ±1 TOA neighbors).
   - **Pass 1 (1,160 cycles):** Reads Ring Buffer → 28-bit DDS/NCO complex mixer (`phi_0 = 0`, 0.03 Hz step) → accumulates complex baseband sum $Z = \sum s[n]$ **strictly over the centered 896 samples `[128..1023]`**. Centering automatically references $\hat{\theta}$ to the payload midpoint (halving worst-case frequency-error phase rotation loss from 1.84 dB to 0.44 dB) and avoids 1.09 dB SNR dilution + preamble phase jumps.
   - **Phase Extraction (18 cycles):** CLZ-normalizes the 28-bit accumulator to 18 bits and runs an iterative **0-DSP CORDIC `atan2`** → $\hat{\theta}_{\text{mid}}$.
   - **Pass 2 (1,160 cycles):** Re-reads the same 1,160 Ring Buffer samples through the same NCO seeded with **`phi_0 = -θ̂_mid`** (eliminating both a separate phase-rotation complex multiplier and a 2-BRAM baseband buffer!), feeding the coherent real output $r[n]$ directly into the **multiplier-free Manchester matched filter**:
     $$m[n] = \sum_{k=0}^{3} r[n+k] - \sum_{k=4}^{7} r[n+k]$$
     *(Optional 16-phase half-sample refinement: $m_{1/2}[n] = m[n] + m[n+1]$ cuts fractional timing loss from ~0.5–0.8 dB to <0.15 dB).* Total Stage 4 latency: **`~2,338 cycles`**.

5. **Stage 5 — Overlapped Sliding CRC-24, Soft-Gated 2-Slot Cuckoo ROM & Validation**
   - **Incremental 1-Bit Sliding CRC-24:** Instead of a multi-level 112-bit XOR tree, a single time-shared 24-bit LFSR (`~24 LUTs`, 1 LUT level, `8×24 = 192 FFs`) updates each of the 8 clock phases incrementally on Stage 4 Pass 2's output stream:
     $$S(o+1) = \text{LFSR\_step}(S(o), b_{\text{in}}) \oplus \big(b_{\text{out}} \cdot (x^{112} \bmod G(x))\big)$$
     During Pass 2's final 256 cycles, every `(phase, offset)` syndrome streams directly into the CRC corrector—**completely overlapping Stage 5 with Stage 4 Pass 2** (total Stage 4+5 latency **`~2,365 cycles` = 18.5 µs @ 128 MHz → 54k–68k candidates/sec**).
   - **CRC Corrector (Compile-Time Selectable Trait):**
     - **Default — Soft-Gated 2-Slot-Bucket Static Cuckoo ROM (`2 × 2048 × 54-bit`):** Packs all 6,328 1- & 2-bit syndromes into 8,192 slots (77.2% load < 89.7% $(2,2)$-Cuckoo threshold; 13-bit tag + 7-bit `pos1` + 7-bit `pos2` = 27 bits/slot). Uses only **6 BRAM36 / 12 EBR18 / 22 M10K** (half the BRAM of `2×8K×27`), **1-cycle lookup**, and gates accepted 2-bit matches by requiring both flipped bits to have low soft magnitude $|m_i|, |m_j| < T_{\text{soft}}$ (cutting 2-bit false positives by **~50×** with zero latency penalty!).
     - **Optional — Dual-Lookup Soft Chase-2/3 Mode (`~3.5 BRAM36`):** Uses a dual-ported 1-bit reverse ROM + top-$K=10\text{–}12$ LRB flipping (supports up to 3-bit correction, +0.5 dB sensitivity gain, early-exit on 0/1-bit match; dual lookup keeps worst-case latency below 32 µs).
   - **Validation & Subsample TOA:** Selects best valid candidate (0-bit > 1-bit > 2-bit, highest decoded coherent correlation $\sum \hat{d}_i m[\tau + 8i]$ among shift duplicates), checks DF17/18 structural rules + 1,024-entry active ICAO cache (1 BRAM36), and performs parabolic subsample TOA interpolation on $\sum \hat{d}_i m[\tau \pm 1 + 8i]$.

6. **Stage 6a / 6b — Portable Frame Output vs. Vendor Shell**
   - **Stage 6a (inside core):** Serializes each decoded message into a 256-bit (8-beat × 32-bit) AXI4-Stream packet (`payload[111:0]`, `flags[15:0]`, `toa_uq48_16[63:0]`, `freq_q1_31[31:0]`, `cn0_q8_8[15:0]`, `seq[15:0]`) backed by a 16–32 frame output FIFO.
   - **Stage 6b (board shell):** PLL/MMCM/CCC, 2-FF reset bridge, CDC async FIFOs, and physical DMA/UART/SPI/GbE/RFIC interface.

---

## 2.1 Fixed-Point Bit-Width & Multi-Vendor Scaling Discipline

To guarantee **single-DSP inference on every vendor** (respecting the signed **`≤18×18`** common denominator of Lattice ECP5 `MULT18X18D`, Intel Cyclone IV/V, and PolarFire `MACC_PA`) while preventing both 0 dBFS FFT overflow and weak-signal quantization loss:

| Stage / Signal | Signed Format | Width | Scaling & Precision Strategy | Overflow / Rounding |
| :--- | :---: | :---: | :--- | :--- |
| **Input IQ (`s_axis_iq`)** | `Q1.15` | 16I + 16Q | 12-bit SDR ADCs placed MSB-aligned (`<<4`) or documented shift; quiet noise ~$-55\text{ dBFS}$ (~58 LSBs) | Symmetric sat. after DC sub |
| **Pre-Twiddle $W_{1792}^{np}$** | `Q1.17` | 18I + 18Q | Quarter-wave `512×18` TDP ROM | Convergent round |
| **128-pt SDF Internal** | `Q2.16` | **18I + 18Q** | Per-stage convergent `÷2` on 6 of 7 stages (`÷64` total); output noise ~20 LSBs (**<0.01 dB NF loss**) | Convergent round + **sym. sat.** |
| **8-Bank FFT History BRAM** | `Q2.16` | **18I + 18Q** (36b) | Exact 36-bit BRAM width; zero overflow on 0 dBFS ADS-B residual carrier | Symmetric sat. |
| **7-Tap Combine Pre-Add** | `Q2.16` | **18I + 18Q** | Convergent `(A ± s_p C) >>> 1` before `18×18` mult (prevents 19-bit 2× DSP split!) | Convergent round |
| **7-Tap Combine Output** | `Q5.16` | 21I + 21Q | Accumulated in native 48-bit/64-bit DSP MAC; scaled to 18-bit before Mag² `18×18` square | Convergent round + sym. sat. |
| **Mag² ($I^2+Q^2$)** | Unsigned | 36-bit → `E6M12` | Exact $I^2+Q^2$ (2 DSPs); log/float compression for OS-CFAR & spur tracker | Round-to-nearest |
| **Stage 4 NCO / Mixer** | `U28` / `Q1.17` | 28b phase / 18I+18Q | 0.03 Hz step; 4-mult complex mix (`<=18×18` inputs) | Convergent round |
| **Stage 4 Phase Accum (`[128..1023]`)** | `Q12.16` | 28I + 28Q | Exact sum of 896 centered samples → CLZ-normalize to 18-bit before CORDIC `atan2` | Zero overflow |
| **Stage 4 Manchester MF ($m[n]$)** | `Q5.16` | 21-bit (→ 16b LLR) | Multiplier-free 8-sample sum/diff (+3 bits) | Exact |
| **Stage 5 Correlation / TOA** | Signed | 28-bit | 112-bit coherent sum $\sum \hat{d}_i m[\tau+8i]$ (0 mults) | Exact |

> **Important:** Digital FFT width **cannot** prevent RF/ADC clipping on very close aircraft — it only prevents digital overflow inside the FFT. Using **symmetric saturation** (never modulo wraparound) everywhere ensures isolated ADC-clipped bursts still decode cleanly.

---

## 2.2 RFIC Front-End Integration (All Zero-IF SDRs)

Zero-IF impairments affect **both** AD9361/AD9363 (AntSDR, USRP, bladeRF 2.0, Pluto) and LMS6002D (bladeRF 1.0):
- **Fixed Manual Gain Control (MGC):** Disable Fast/Slow AGC (mid-burst gain steps break coherent integration). Set fixed MGC so quiet 8 MHz thermal noise sits around **$-55\text{ dBFS}$** (~2–4 LSBs RMS on 12-bit ADC).
- **Disable Continuous Baseband DC Tracking:** On AD9361/AD9363, set `bb_dc_offset_tracking_en = 0` (startup init calibration only); active DC tracking notches out the Mode-S residual carrier at 0 Hz.
- **Zero-DSP +500 kHz LO Offset:** Tune $f_{\text{LO}} = 1090.5\text{ MHz}$ (moving Zero-IF DC away from the 99% cluster of ±50 kHz crystal-locked transponders while keeping ICAO ±1 MHz main lobes inside a ±3.5 MHz AD936x 128-tap RX FIR). **No continuous NCO mixer is needed before Stage 1** — simply shift Stage 2's search window to $[-1.5, +0.5]\text{ MHz}$, keep the Stage 0 gated DC blocker + ±2-bin DC notch enabled, and add $+500\text{ kHz}$ to output frequency metadata.
- **LMS6002D (bladeRF 1.0) Anti-Aliasing Fix:** Because LMS6002D lacks an internal decimation FIR (only a 5th-order 3.84/5.0 MHz analog LPF), sample at **16 Msps** (5.0 MHz LPF, +1.5 MHz LO offset) and run a lightweight 2× FPGA half-band DDC → 8 Msps (also an optional upgrade on AD936x for total DC + I/Q image immunity).

---

## 3. Audited Multi-Vendor FPGA Resource Usage

*DSP counts are in **signed `18×18` multiplier equivalents** (using standard 4-mult complex multipliers with `≤18`-bit inputs; Cyclone V Variable-Precision DSP blocks hold **two** `18×18` mults each, so Cyclone V DSP block count is roughly half). BRAM counts reflect **exact native aspect-ratio packing** across all five architectures.*

| Subsystem | 6-LUTs | FFs | DSP (`18×18`) | Xilinx BRAM36 | Cyclone V M10K | Cyclone IV M9K | Lattice EBR18 | PolarFire LSRAM |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Stage 0+1:** DC Block + Ping-Pong + Pre-Twiddle + 128-pt SDF + 8-Bank (`2048×36`) + 7-Tap | 2,900–4,200 | 3,100–4,600 | 24 *(4m+CSD)* | **17** | **66** | **68–69** *(incl. SDF)* | **34** | **34** |
| **Stage 2:** Mag² + Mode-S Mask + CW Spur Tracker (`2048×18`) + OS-CFAR + Parabolic Freq | 1,000–1,800 | 1,100–2,000 | **2** | **1** | **4** | **4** | **2** | **2** |
| **Stage 3:** 16k×32 IQ Ring (`8k×64` packed) + `64×72` Trigger FIFO + Stale Guard | 300–600 | 350–700 | 0 | **17** | **54** *(66 naive)* | **66** | **34** | **28** *(30 naive)* |
| **Stage 4:** 2-Pass NCO Mixer + CORDIC `atan2` + Manchester MF + Energy Delay | 1,400–2,400 | 1,600–2,600 | **4** | **1** | **3** | **3** | **2** | **2** |
| **Stage 5 (Default):** Sliding CRC-24 + **2-Slot Soft-Gated Cuckoo (`2×2K×54`)** + ICAO + TOA | 1,900–3,200 | 2,300–3,600 | **0–2** | **7.5** | **27** | **29** | **15** | **15** |
| **Stage 6a+6b:** AXI4-Stream Framing, CSR, CDC Async FIFOs | 800–1,800 | 1,000–2,200 | 0 | **1.5–2** | **2–4** | **2–4** | **2–3** | **2–3** |
| **Total — Audited Full Spec** *(2× FFT, 16k Ring, 2-Slot Soft-Gated Cuckoo)* | **8.3k–14.0k** | **9.5k–15.7k** | **30–32** *(16–18 CV blks)* | **45–48** | **156–160** | **172–177** | **89–91** | **83–85** |
| **BRAM-Opt A** *(2× FFT, 8k Ring, 2-Slot Soft-Gated Cuckoo)* | 8.3k–14.0k | 9.5k–15.7k | 30–32 | **37–40** | **130–134** | **140–145** | **73–75** | **70–72** |
| **BRAM-Opt B** *(2× FFT, 8k Ring, Dual-Lookup Soft Chase-2/3 1-Bit ROM)* | 8.8k–14.6k | 9.8k–16.2k | 30–32 | **33–36** | **114–118** | **122–127** | **65–67** | **62–64** |
| **Hybrid SoC Fabric** *(Stages 0–3 only: 16k / 8k Ring, excl. vendor RFIC/DMA shell)* | 4.2k–6.6k | 4.6k–7.3k | 26 | **36** *(28 w/ 8k)* | **125** *(99 w/ 8k)* | **139** *(107 w/ 8k)* | **71** *(55 w/ 8k)* | **65** *(52 w/ 8k)* |

> **Conversion factors:** Multiply 6-LUTs by ~1.4–1.6× for 4-LUT fabrics (**~12k–21k 4-LUTs** on ECP5/PolarFire/Cyclone IV) and ~0.7–0.8× for Cyclone V ALMs (**~6.2k–10.5k ALMs**).
>
> **Why 1× FFT spacing is NOT recommended:** Dropping 2× → 1× saves ~8 BRAM36, but increases worst-case rectangular-window scalloping loss from **0.91 dB** to **3.92 dB** (**+3.01 dB** penalty, bringing combined worst-case time+freq loss from **1.55 dB** to **4.56 dB**) and breaks standard parabolic interpolation (requiring complex Jacobsen estimation). Keeping 2× sub-bin spacing is strongly recommended; use **8k ring + 2-slot Cuckoo (`37–40 BRAM36`)** or **Soft Chase (`33–36 BRAM36`)** for smaller devices instead.

---

## 4. Target FPGA Device Sizing & Cost Matrix

Recommendations account for **25–40% headroom** for timing closure, RF/ADC shells, and future DSP additions.

### 4.1 Standalone FPGAs & Dev Boards (Custom PCB or External RF/ADC Front-End)

*Prices are representative USD retail/authorized-distributor (DigiKey/Mouser) figures; bare-IC pricing is Qty 1 (expect ~20–40% lower at 100+ pcs).*

| FPGA Model (Representative Dev Board) | Logic | DSP (`18×18`) | On-Chip Block RAM | Bare IC (Qty 1) | Dev Board Price | Target fmax & Fit Assessment |
| :--- | :--- | :---: | :--- | :---: | :---: | :--- |
| **Artix-7 `XC7A50T`** / **Spartan-7 `XC7S50`** *(Arty S7-50)* | 32.6k 6-LUTs | 120 | 75 BRAM36 (2.7 Mb) | **~$76** (`7A50T`) / **$79–$130** (`7S50`) | **$215 – $228** *(Arty S7-50)* | **160 MHz — Budget pure-FPGA sweet spot** (~35–43% LUT, ~27% DSP, ~60–64% BRAM). |
| **Artix-7 `XC7A100T`** *(Arty A7-100T)* | 63.4k 6-LUTs | 240 | 135 BRAM36 (4.86 Mb) | **~$192** | **~$322** | **160–200 MHz — Best for R&D / growth** (room for SIC or 2-channel diversity). |
| **Artix-7 `XC7A35T`** *(Arty A7-35T)* | 20.8k 6-LUTs | 90 | 50 BRAM36 (1.8 Mb) | **$70 – $81** | **$135 – $150** | **128–160 MHz — Fits comfortably with BRAM-Opt A (`37–40 BRAM36`)**, tight at full spec (`45–48`). Skip on custom PCBs since `XC7A50T` costs nearly the same. |
| **Zynq `XC7Z020`** *(PYNQ-Z2 / Arty Z7-20)* | 53.2k 6-LUTs + dual ARM A9 | 220 | 140 BRAM36 (4.9 Mb) | **$131 – $191** | **$130 – $220** *(PYNQ-Z2)* / **$322 – $397** *(Arty Z7-20)* | **160 MHz — Best standalone SoC value**; 1 GbE enables 256 Mbps HIL replay on PYNQ-Z2. |
| **Lattice ECP5 `LFE5U-85F`** *(ULX3S 85F)* | 84k 4-LUTs | 156 | 208 EBR18 (3.74 Mb) | **$75 – $107** | **$210 – $275** | **128 MHz (`-6` grade) / 160 MHz (`-8`) — Best bare-IC value & OSS CI canary** (~25% LUT, ~20% DSP, ~43% EBR18). |
| **Microchip PolarFire `MPF100T`** *(Icicle Kit — SoC 250K)* | 109k 4-LUTs | 336 | 352 LSRAM (7.6 Mb) | **$154** *(std)* / **$294** *(sec)* | **$489 – $1,188** *(Icicle Kit)* | **128–160 MHz (`STD`) — Best for LEO CubeSat / low-power** (non-volatile flash, SEU-immune; ~24% LSRAM). |
| **Cyclone V SE `5CSEMA4`** *(Terasic DE0-Nano-SoC)* | 15.1k ALMs (~40k LEs) + dual ARM A9 | 116 *(58 blks)* | 224 M10K (2.24 Mb) + 1 GB DDR3 | *Varies / allocation* | **~$166** | **160 MHz (`-6`) — Great Hybrid SoC value** (1 GbE + DDR3); **Full Pure-FPGA also fits on-chip** (`156–160 M10K` = 70%, `6–10k ALMs` = 40–66%) using 2-slot Cuckoo + `8k×64` packing! |
| **Cyclone IV E `EP4CE22`** *(Terasic DE0-Nano)* | 22.3k 4-LEs | 66 | 66 M9K (0.59 Mb) + 32 MB SDRAM | **~$55** | **$108 – $120** *(~$87 acad.)* | **Too small for pure-FPGA** (severely M9K-starved; only viable as a stripped 1× FFT trigger using external SDRAM). |

> [!WARNING]
> **Physical 256 Mbps I/Q Ingress on Standalone Dev Boards:** Streaming 8 Msps × 16-bit I/Q requires **256 Mbps** (192 Mbps at 12-bit). `PYNQ-Z2`, `DE0-Nano-SoC`, `Arty S7/A7`, and `ULX3S-85F` lack FMC/SYZYGY connectors and have fixed **3.3V** (or 2.5/3.3V) headers—they **cannot wire directly to 1.8V RFICs** (AD936x/LMS7002M) without a level-shifting carrier PCB, and PMODs with 200 Ω series resistors cap around ~25 MHz. Realistic paths for standalone boards are:
> 1. **1 GbE Hardware-in-the-Loop (HIL) Replay (`PYNQ-Z2` / `DE0-Nano-SoC`):** Stream 256 Mbps CS16 over 1 GbE → ARM DDR3 → AXI-DMA → FPGA core (not possible over Arty S7 USB-UART or Arty A7 100 MbE).
> 2. **3.3V Parallel CMOS IF-ADC Daughterboard:** Analog 1090 MHz → ~4–20 MHz IF feeding a 3.3V 12/14-bit CMOS ADC (16–32 Msps real → FPGA DDC to 8 Msps I/Q) across 40-pin headers.
> 3. **Live RFIC Capture:** Use an all-in-one SDR+FPGA (below), an FMC/SYZYGY board (e.g., ZedBoard + AD-FMCOMMS2/3), or a custom PCB with 1.8V I/O banks.

### 4.2 All-in-One SDR + FPGA Platforms (Run the Receiver Inside the SDR)

Connecting the RFIC's 8 Msps I/Q bus directly to the onboard FPGA eliminates high-bandwidth USB streaming and outputs only a few kbps of decoded ADS-B frames:

| SDR Platform | Onboard FPGA | Total Resources | Bare IC (Qty 1) | Complete SDR Price | Target fmax & Fit Assessment |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **AntSDR E200 / E310** | **Zynq `XC7Z020`** (+ dual ARM A9) | 53.2k 6-LUTs · 220 DSP · 140 BRAM36 (4.9 Mb) | **$131 – $191** | **$250 – $350** *(E200 AD9363)* / **$450 – $700+** *(E310 AD9361)* | **160 MHz — Top all-in-one pick.** AD9363 & AD9361 perform identically at 1090 MHz/8 Msps; 1 GbE + 2R2T diversity ready. *(Verify genuine `XC7Z020` SKU—sub-$200 clones often ship with `XC7Z010`!)* |
| **USRP E310** | **Zynq `XC7Z020`** (+ dual ARM A9) | 53.2k 6-LUTs · 220 DSP · 140 BRAM36 (4.9 Mb) | **$131 – $191** | **$5,000 – $6,000+** *(new)* | **160 MHz** — Industrial ruggedized Zynq-7020 equivalent. |
| **bladeRF 2.0 micro xA9** | **Cyclone V `5CEFA9`** | 113.6k ALMs · 684 `18×18` (342 blks) · 1,421 M10K (14.2 Mb) | *Allocation / several $100s* | **$720 – $860+** | **128–160 MHz** — Massive headroom alongside AD9361/FX3; supports SIC or 2R2T diversity. |
| **bladeRF 2.0 micro xA4** | **Cyclone V `5CEFA4`** | 18.5k ALMs (~49k LE) · 132 `18×18` (66 blks) · 308 M10K (3.08 Mb) | **~$93** | **$540 – $600** | **128 MHz (`-7/-8`) — Full 2× pure-FPGA fits** (~51% M10K, ~25% DSP for core; ~70–75% total with stripped RX-only AD9361/FX3 glue). |
| **bladeRF 1.0 x115** *(legacy)* | **Cyclone IV E `EP4CE115`** | 114.5k 4-LEs · 266 `18×18` · 432 M9K (3.89 Mb) | **~$776** *(legacy)* | **~$780** *(resale varies)* | **128 MHz (`C8`) — Comfortable pure-FPGA fit** (~20–30% LE, ~15% mult, ~46–51% M9K incl. baseline HDL). Poor BOM choice for new PCBs. |
| **bladeRF 1.0 x40** *(legacy)* | **Cyclone IV E `EP4CE40`** | 39.6k 4-LEs · 116 `18×18` · 126 M9K (1.13 Mb) | **~$103** | *~$420 historical* *(scarce resale)* | **Too small for pure-FPGA** (M9K-starved once Nios II/FX3/LMS glue takes ~25–45 M9K). Viable only as a raw 8 Msps USB 3.0 SDR into host `more1090`. |
| **LimeSDR Mini 2.0** | **Lattice `LFE5U-45F`** | 44k 4-LUTs · **72** `18×18` · 108 EBR18 (1.94 Mb) | **$41 – $62** | **~$399** | **128 MHz — Tight** once LMS7002M/USB glue is included; requires BRAM-Opt B (`65–67 EBR18`). |
| **ADALM-Pluto (PlutoSDR)** | **Zynq `XC7Z010`** (+ dual ARM A9) | 17.6k 6-LUTs · 80 DSP · 60 BRAM36 (2.1 Mb) | **~$96** | **$150 – $250** | **128–160 MHz (`-1`) — Viable ONLY as Hybrid SoC with Maia-SDR-style stripped TX-less ADI HDL** (~2.5k LUTs / 4 BRAM36) + **8k ring (`28 BRAM36`) or DDR3 ring** (stock ADI HDL leaves insufficient fabric/BRAM). |

#### BOM & Cost Selection Takeaways
- **Custom PCB (pure-FPGA):** **`LFE5U-85F` (~$75)** or **`XC7A50T` (~$76)** deliver the best bare-silicon price/performance for a full 8 Msps receiver. Avoid `XC7A35T` (same price as `XC7A50T` with 33% less BRAM) and avoid Cyclone IV (`EP4CE115` legacy silicon costs ~$776).
- **One-off / prototype dev board:** Subsidized SoC boards like **PYNQ-Z2 (~$130–$220)** and **DE0-Nano-SoC (~$166)** cost roughly the same as a single loose SoC chip at Qty 1 and include 1 GbE for 256 Mbps HIL replay.
- **All-in-one SDR + FPGA:** **AntSDR E200/E310** (genuine `XC7Z020`) gives the highest FPGA+RFIC value per dollar; **ADALM-Pluto** (~$150–$250) is the cheapest entry point if willing to strip ADI's baseline HDL for a Hybrid SoC split.

---

## 5. Pure-FPGA vs. Hybrid SoC Partitioning & Release Scope

| Approach | Core Fabric Workload | + Typical Vendor Shell / RFIC / DMA Overhead | CPU Workload | Best Use Case |
| :--- | :--- | :--- | :--- | :--- |
| **Pure-FPGA (v1 Baseline)** *(Artix-7 50T/100T, ECP5-85F, DE0-Nano-SoC, AntSDR, bladeRF xA4/xA9/x115, PolarFire)* | Stages 0–6a (`8.3–14k` 6-LUTs, `30–32` DSPs, `45–48` BRAM36 full / `33–40` opt.) | +2–6k LUTs, +4–15 BRAM36 (depending on RFIC/DMA/FX3) | None (raw decoded frames over AXI-Stream / UART / SPI / GbE) | Deterministic, standalone, ultra-low-power sensor or LEO CubeSat payload without Linux overhead. |
| **Hybrid SoC** *(Zynq `XC7Z020`, stripped Pluto `XC7Z010`, Cyclone V SoC)* | Stages 0–3 (`4.2–6.6k` 6-LUTs, `26` DSPs, `36` BRAM36 w/ 16k ring or `28` w/ 8k ring) | +2.5k LUTs / 4 BRAM (stripped ADI HDL) to +8k LUTs / 18 BRAM (stock ADI HDL) | ARM runs `more1090`'s Rust demodulator, blind decoder, ICAO heuristics, and `readsb`/`tar1090` on DMA'd 1,160-sample bursts (~0.5–3 MB/s typical) | Fastest development & easy iteration on v2 algorithms (SIC, multi-antenna MRC, soft Chase-3) while offloading ~90% of CPU FFT load. |

- **v1 FPGA Baseline Scope:** Single-channel 8 Msps coherent receiver, 2× sub-bin 896-pt FFT, Mode-S ±1.1 MHz search + CW spur blanker, 2-pass Stage 4, overlapped sliding CRC-24, compile-time selectable **2-slot Soft-Gated Cuckoo ROM** or **Dual-Lookup Soft Chase-2/3**, DF17/DF18 validation + active ICAO cache.
- **v2 / ARM Hybrid Extensions:** Successive Interference Cancellation (SIC), 2-antenna coherent MRC/beamforming (on AntSDR / bladeRF 2.0 2R2T), 16-phase half-sample refinement, and optional non-coherent / DF11–DF21 fallback.
