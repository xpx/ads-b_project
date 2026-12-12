# High-Sensitivity ADS-B Receiver Research (Based on `more1090`)

> [!NOTE]
> This report synthesizes Daniel Estévez's (EA4GPZ) October 26, 2026 article, ["A high-sensitivity ADS-B receiver"](https://destevez.net/2026/10/a-high-sensitivity-ads-b-receiver/), and his accompanying open-source Rust project [`more1090`](https://github.com/daniestevez/more1090) ([docs.rs/more1090](https://docs.rs/more1090/), Apache 2.0 / MIT), alongside RF hardware, compute, and DSP extension analysis for building a receiver system based on this architecture.

---

## 1. Core Breakthroughs of Estévez's Architecture

Conventional open-source ADS-B decoders (`dump1090`, `readsb`, etc.) descend from RTL-SDR-era constraints and leave several decibels of sensitivity and collision resilience on the table. `more1090` replaces every stage of the traditional receiver with modern coherent DSP:

| Design Dimension | Traditional Decoders (`dump1090` / `readsb`) | `more1090` Architecture | Engineering Impact |
| :--- | :--- | :--- | :--- |
| **Sample Rate & Format** | 2.0–2.4 Msps, 8-bit IQ | **8 Msps IQ** (`CF32` complex float32) | Captures the full **4 MHz main lobe** of 0.5 µs Mode-S pulses plus ±1 MHz transponder frequency tolerance (4 samples/pulse, 8 samples/bit). |
| **Demodulation Model** | Non-coherent envelope / magnitude detection | **Coherent demodulation** (residual-carrier PCM/PM/bi-phase-L) | Gains **~2 dB** in weak-signal sensitivity and provides inherent rejection of quadrature-phase (90° offset) interference. |
| **Detection & Sync** | 8 µs preamble pattern matching (4 pulses) | **FFT residual-carrier detection** across full 112 µs payload (**preamble discarded**) | Uses **100%** of payload energy instead of only **3.3%** (4 of ~120 pulses); immune to transponders whose preamble phase differs from payload phase. |
| **Symbol Timing** | Derived from preamble edge alignment | **Blind decoding** across clock phases and bit offsets + parabolic TOA interpolation | Eliminates preamble failure modes; viable because clock drift over 112 µs is negligible. |
| **Message Scope** | Mode-A/C + multiple Mode-S DF types | Strictly **DF17 & DF18** (Mode-S Extended Squitter) | Avoids message types whose 24-bit CRC is XORed with aircraft/interrogator IDs, maximizing validation integrity. |
| **Compute Profile** | Ultra-lightweight (runs on Pi Zero) | CPU-intensive overlapped FFTs (~4× real-time on 1 modern x86-64 core) | Trades embedded compute simplicity for near-theoretical sensitivity (<1 dB from coherent bound). |

---

## 2. Signal Model: Mode-S as PCM/PM/bi-phase-L

A key theoretical insight of Estévez's work is recognizing that modern solid-state aircraft transponders emit **phase-coherent** pulse sequences across a Mode-S reply (evidenced directly by a prominent spectral carrier line at 1090 MHz).

Under pulse-to-pulse phase coherence, Mode-S 1 Mbps Pulse Position Modulation (PPM — 0.5 µs pulse in either the first or second half of each 1 µs bit period) is mathematically identical to **PCM/PM/bi-phase-L** (residual-carrier phase modulation with Manchester-encoded data), a standard deep-space spacecraft telemetry modulation:

- Subtracting a constant DC offset of $0.5$ from the unipolar $\{0, 1\}$ PPM pulse train yields a balanced $\{-0.5, +0.5\}$ Manchester waveform.
- **50% of transmitted power** resides in the **residual carrier** (ideal for FFT detection, coarse timing, and carrier frequency/phase estimation).
- **50% of transmitted power** resides in the **Manchester-encoded data** (112 bits over 112 µs).

> [!IMPORTANT]
> **Why the preamble is discarded:** A long Mode-S reply contains 112 data pulses and only 4 preamble pulses. Relying on the preamble uses only ~3.3% of total message energy, and real-world captures show some transponders transmit preamble pulses with a different carrier phase than the payload. Treating the 112 µs payload's residual carrier as the primary detection target solves both problems simultaneously.

---

## 3. DSP Pipeline Breakdown

```mermaid
flowchart LR
    IQ["8 Msps CF32 IQ Input (stdin / SigMF)"] --> FFT["896-pt Overlapped FFT (7 x 128-pt, step 128)"]
    FFT --> DET["1D Max-over-Freq Detection & Noise Floor"]
    DET --> FREQ["Fine Freq Estimation (Parabolic Interp)"]
    FREQ --> MIX["Frequency Shift & Carrier Phase Sync"]
    MIX --> BLIND["Blind Decoding (Clock Phases & ~256 Bit Offsets)"]
    BLIND --> CRC["CRC-24 + 1/2-Bit Error Correction"]
    CRC --> VAL["False-Positive Validation (DF17/18 Fields & ICAO)"]
    VAL --> OUT["Decoded Output (AVR -> tar1090 / SigMF + TOA, Freq, C/N0)"]
```

### Stage-by-Stage Technical Parameters

1. **Overlapped Spectrogram / Matched-Filter FFT**
   - **FFT Length:** A 112 µs ADS-B payload at 8 Msps spans exactly **896 samples** ($896 = 7 \times 128$). Using an 896-point FFT directly matches the rectangular payload envelope (acting as a matched filter for the residual carrier) rather than forcing a 1024-point power-of-two FFT.
   - **Efficient Decomposition & Overlap:** The 896-point FFT is computed in terms of **7 shorter 128-point FFTs**, stepped by **128 samples** (overlap of $6/7 \approx 85.7\%$). This caps time-alignment loss at **0.64 dB worst-case** and **0.31 dB average**.
   - **Sub-Bin Frequency Resolution:** To prevent scalloping loss when a transmitter falls between FFT bins, sub-bin spacing is evaluated (Estévez notes zero-padding and multi-offset FFTs are mathematically equivalent, with zero-padding costing more operations).
   - **1D Detection Reduction:** Rather than running an expensive 2D local-maxima search in time and frequency, `more1090` takes the **maximum across frequency** at each time step. Because two overlapping messages arriving simultaneously at different frequencies generally cannot both be decoded anyway (unless one is much weaker), reducing to 1D saves major compute with minimal sensitivity penalty.

2. **Fine Parameter Estimation**
   - **Carrier Frequency:** Refined via **parabolic interpolation** on the peak FFT bin and its two immediate neighbors (reaching sub-bin accuracy well below $0.1 / T_{\text{msg}}$).
   - **Time of Arrival (TOA):** Integer sample alignment is refined by neighbor comparisons, followed by **parabolic interpolation** over candidate message powers for subsample TOA precision.
   - **Signal Quality:** Estimates and outputs exact TOA, carrier frequency, and $C/N_0$ for every decoded message.

3. **Coherent Demodulation & Blind Decoding**
   - After frequency/phase alignment to the residual carrier, the receiver performs matched filtering for the nearly rectangular 0.5 µs pulses and brute-force **blind decoding** across candidate clock phases and bit offsets (~256 bit offsets).
   - Because the message is only 112 µs long, symbol clock drift across the frame is negligible.

4. **CRC-24 Error Correction & False-Positive Mitigation**
   - `more1090` applies up to **1-bit and 2-bit CRC error correction** to recover weak frames ($1 + 112 + \binom{112}{2} = 6,329$ valid syndromes out of $2^{24}$).
   - **Zero-Padded Shift & Collision Hazard:** Mode-S CRC-24 initializes its register to zero with no final XOR. Consequently, **zero-padded linear shifts** (where shifted-out and shifted-in bits are all zeros) also pass CRC. More significantly in practice, testing ~256 bit offsets against 6,329 valid syndromes creates a random syndrome collision rate of $\approx 9.2\%$ per candidate before header filtering ($\approx 0.60\%$ after DF17/18 filtering, ~0.2–0.3% after TC/CA checks).
   - **Mitigation:** `more1090` enforces secondary structural checks (validating DF17/DF18 fields and filtering suspicious single-appearance ICAO addresses decoded via 2-bit correction). Soft-magnitude gating (requiring flipped bits to lie among the least-reliable Manchester symbols) cuts 2-bit false positives by an additional ~50×.

---

## 4. Benchmarks & Included Tooling

The `more1090` repository provides three core components:
- **`more1090`** (library + CLI): Reads 8 Msps `CF32` IQ from `stdin` or SigMF files; outputs AVR messages (compatible with `tar1090` / `readsb --net-only`) or SigMF annotations.
- **`more1090-simulator`**: Synthesizes Mode-S and Mode-A/C replies using a polyphase filterbank for arbitrary fractional delays; supports both isolated fixed-$C/N_0$ snippets and realistic Poisson-process traffic/collision scenarios (plus background noise / adjacent interference modeling).
- **`more1090-benchmark`**: Measures sensitivity curves (decode probability vs. $C/N_0$) and throughput.

### Reported Performance Results
- **Theoretical Margin & $C/N_0$ Conventions:** Operates within **< 1 dB** of the theoretical coherent demodulation limit. Note the 3 dB steps between ADS-B power definitions (50% duty cycle; 50% power in carrier, 50% in data): at 50% PER with 2-bit CRC ($E_{b,\text{data}}/N_0 \approx 2.93\text{ dB}$), **residual-carrier** $C_{\text{carrier}}/N_0 \approx 62.9\text{ dB}\cdot\text{Hz}$, **total average burst** $C_{\text{avg}}/N_0 \approx 65.9\text{ dB}\cdot\text{Hz}$, and **peak pulse** $P_{\text{peak}}/N_0 \approx 68.9\text{ dB}\cdot\text{Hz}$. Under total average burst power ($C_{\text{avg}}/N_0$):
  - **FFT carrier detection** reaches ~100% down to **~63 dB·Hz** ($P_{\text{detect}} \approx -110\text{ dBm}$ at $NF_{\text{sys}} = 1.0\text{ dB}$).
  - **Frame decoding** approaches the coherent floor at **~66 dB·Hz** ($P_{\text{decode}} \approx -107\text{ dBm}$), reaching high decode probability by **~68–70 dB·Hz**.
- **Real-World Recording (Madrid, USRP B205mini):** On a 20-second 8 Msps 16-bit IQ capture (decimated via GNU Radio to 2.4 Msps for `readsb`), `more1090` decoded **2,633** extended squitter messages, yielding **2,582 "probably good"** messages after filtering ~25 invalid formats and ~26 suspicious single-observation 2-bit corrections — substantially outperforming `readsb` on the same recording.
- **CPU Throughput:** Runs single-threaded at roughly **4× real-time** on a modern x86-64 laptop CPU (too heavy for older Raspberry Pis; potentially feasible on high-end ARM SBCs like Raspberry Pi 5 or mini-PCs).

---

## 5. System Design: Building an ADS-B Receiver Around This Work

If you are designing a complete receiver station (terrestrial fringe tracking or LEO/high-altitude reception) based on `more1090`, the RF front-end and SDR must preserve the bandwidth, noise figure, and linearity that the DSP exploits.

### 5.1 RF Front-End Chain & Filter/LNA Ordering
1. **Antenna:** 1090 MHz collinear omni (5–9 dBi) for terrestrial horizon coverage, or RHCP/high-gain directional/patch array for targeted sectors or LEO satellite footprints.
2. **Filter vs. LNA Placement (Friis Noise Figure Impact):** Assuming a 0.7 dB NF / 18 dB gain / $\ge +33\text{ dBm}$ OIP3 LNA, 2.5 dB IL SAW filter, 0.8 dB IL cavity/ceramic BPF, 3 dB coax, and 5 dB SDR NF:

| Front-End Topology | Est. $NF_{\text{sys}}$ | $P_{\text{decode}}$ (@ 66 dB·Hz) | OOB Overload Immunity | Recommendation |
| :--- | :---: | :---: | :---: | :--- |
| **A. LNA → SAW → Coax → SDR** | ~1.2–1.3 dB | -106.7 dBm | Low pre-LNA | Best for rural / quiet / LEO sites (use high-IIP3 LNA). |
| **B. SAW → LNA → Coax → SDR** | ~3.5–3.8 dB | -104.3 dBm | Excellent | **Avoid if possible** — 2.5 dB SAW insertion loss before LNA negates `more1090`'s ~2 dB coherent gain. |
| **C. Cavity/Ceramic BPF (0.8 dB) → LNA → SAW** | ~1.7 dB | -106.3 dBm | Excellent | **Gold standard** for urban / airport-adjacent stations. |
| **D. Dual-Stage (LNA1 → SAW1 → LNA2 → SAW2)** | ~1.0–1.2 dB | -106.8 dBm | Good | Best compact masthead PCB compromise. |

   *(Note: A 10–30 MHz 1090 MHz SAW rejects cellular/LTE and 1030 MHz SSR interrogators, but near-band DME channels and Mode-A/C ±3 MHz replies still enter the 8 MHz passband and must be rejected in DSP.)*

### 5.1.1 Gain Staging, ADC Dynamic Range & Zero-IF Impairments
- **Realistic Near-Far Range & Input Protection:** A 500 W (+57 dBm) transponder into a 6 dBi antenna delivers ~$-30\text{ dBm}$ at 1 km and ~$-16\text{ dBm}$ at 200 m (airport perimeter). After a +20 dB external LNA, a $-16\text{ dBm}$ burst hits **+4 dBm** — exceeding the AD9361/AD9363 absolute maximum input (**+2.5 dBm**). Use moderate LNA gain (12–16 dB) and/or a PIN limiter near airports.
- **12-Bit ADC Dynamic Range Reality (~58–62 dB unclipped):** Placing the 8 MHz thermal noise floor (~$-103.5\text{ dBm}$ at 1.5 dB NF) ~12–15 dB above ADC quantization noise (~$-55\text{ dBFS}$, 2–4 LSBs RMS) leaves **~55–58 dB** of unclipped headroom above noise. Very close aircraft (> $-48\text{ dBm}$ at antenna) will hard-clip a 12-bit ADC: isolated clipped bursts still decode cleanly if the analog front-end recovers without droop and the digital pipeline uses **symmetric saturation** (never modulo wraparound), though clipping ruins simultaneous weak-signal collisions and SIC reconstruction.
- **Fixed Manual Gain Control (MGC):** Do **not** use Fast or Slow Attack AGC — stepping gain mid-burst destroys coherent integration across the 112 µs payload, while slow AGC pumps erratically on bursts/DME. Set fixed MGC so quiet 8 MHz thermal noise sits around **$-55\text{ dBFS}$**.
- **Zero-IF LO Offset & DC Tracking (AD936x & LMS6002D):** Never leave Zero-IF LO at 1090.000 MHz with continuous baseband DC tracking enabled (`bb_dc_offset_tracking_en`) — the DC tracker eats the Mode-S residual carrier, and LO leakage sits directly atop modern ±50 kHz transponders. Disable continuous BB DC tracking (init cal only), apply a **+500 kHz LO offset** (`1090.5 MHz` — keeping ICAO ±1 MHz main lobes inside a ±3.5 MHz RX FIR; or use **16 Msps + 2× DDC + +1.5 MHz LO offset** for full image & DC clearance), and pair with a gated digital DC blocker / DC bin mask.

### 5.2 SDR Hardware Comparison (for 8 Msps IQ Requirement)

> [!WARNING]
> Standard **RTL-SDR** dongles (max ~2.4–3.2 Msps, 8-bit ADC) are fundamentally incompatible with `more1090`'s 8 Msps full-main-lobe design. High linearity and ≥12-bit ADC resolution are critical to maximize unclipped near-far headroom.

| SDR Platform | ADC Bits | Native 8 Msps IQ? | Suitability for `more1090`-Class Receiver |
| :--- | :---: | :---: | :--- |
| **USRP B205mini / B200mini / B210** | 12-bit | **Yes** | **Reference platform** used by Estévez; clean AD936x RF front-end, USB 3.0, rock-solid 8 Msps streaming. |
| **AntSDR E200 / E310** | 12-bit | **Yes** | Excellent all-in-one SDR + **Zynq-7020** FPGA + 1 GbE (AD9363/AD9361 both fully cover 1090 MHz @ 8 Msps; verify `XC7Z020` SKU vs. `7010` clones). |
| **BladeRF 2.0 micro (xA4 / xA9)** | 12-bit | **Yes** | Excellent fit (AD9361, USB 3.0, onboard Cyclone V FPGA capable of running the receiver directly). |
| **SDRplay RSP1B / RSPdx** | 14-bit | **Yes** (up to 10 MHz BW) | Strong dynamic range (14-bit ADC) at lower cost than USRP; stream via SoapySDR/API to `CF32` `stdin`. |
| **Airspy R2** | 12-bit | **No** (10 Msps IQ / 20 Msps real) | High dynamic range & proven ADS-B track record; requires **4/5 rational resampling** (10 → 8 Msps) before piping into `more1090`. |
| **Airspy Mini** | 12-bit | **No** (6 Msps IQ / 12 Msps real) | Requires **4/3 upsampling** (6 → 8 Msps); ~4.8–5.0 MHz usable passband covers modern ±50 kHz ADS-B cleanly, with slight roll-off near ICAO ±1 MHz edges. |
| **LimeSDR Mini 2.0** | 12-bit | **Yes** | Capable of 8 Msps over USB 3.0; watch out for DC spike & calibration stability. |
| **ADALM-Pluto (PlutoSDR)** | 12-bit | **Bottlenecked** | AD9363 supports 8 Msps internally, but has **USB 2.0 only** (no native 1GbE — USB-Ethernet still hits ~25–35 MB/s USB 2.0 limit). Bypass requires **onboard FPGA processing** (stripped TX-less ADI HDL). |
| **HackRF One** | 8-bit | **Yes** | Works for lab experiments/testing, but 8-bit ADC & higher noise figure severely limit near-far weak-signal sensitivity. |

### 5.3 Compute & Software Stack
- **Host Compute:** Compact x86-64 mini-PC (e.g., Intel N100/N305 or AMD Ryzen mini-PC) easily handles real-time 8 Msps `more1090` plus resampling/visualization with headroom to spare; ARM SBCs (Raspberry Pi 5 / RK3588) are worth benchmarking if low power is required.
- **Visualization Pipeline:** `SDR capture (SoapySDR / uhd_rx_cfile / rx_sdr)` → optional resampler → `more1090` (outputs AVR) → `readsb --net-only` → `tar1090` web map (or feed aggregators).

---

## 6. High-Value Research & Engineering Extensions

If the goal of this project is to **build upon or extend** Estévez's work rather than just deploy `more1090` as-is, several promising research directions stand out:

1. **Successive Interference Cancellation (SIC) & CW Spur Mitigation**
   - `more1090` currently reduces detection to 1D (max over frequency), which cannot decode two simultaneous colliding messages and is vulnerable to persistent CW spurs (LO leakage, clock spurs) blinding weaker aircraft.
   - Adding a **per-bin persistent spur whitener/blanker** and a **Mode-S ±1.1 MHz search mask** eliminates CW/Mode-A/C/DME blinding immediately. Beyond that, reconstructing and subtracting a decoded coherent burst (using estimated TOA, carrier frequency, phase, amplitude, and all 112 bits) from the 8 Msps IQ buffer enables true SIC for weaker colliding messages underneath (note: unclipped ADC bursts are required for accurate cancellation).

2. **Soft-Decision CRC Decoding (Soft-Gated Cuckoo / Chase-2 & Chase-3)**
   - Replacing hard-decision 1–2 bit syndrome flipping with **soft-decision reliability metrics** (Manchester matched-filter $|m_i|$ LLRs) either by gating 2-bit Cuckoo matches to the top-$K=16$ least-reliable bits (~50× lower FPR at 1-cycle latency) or running **Chase-3** over $K=10\text{–}12$ LRBs (+0.5 dB sensitivity gain and 20–40× lower FPR than hard 2-bit).

3. **SIMD, Multi-Threading & GPU/FPGA Offload**
   - Chunking the 8 Msps stream (with ≥896-sample overlap) across worker threads, optimizing the 7×128-point FFT + blind decoder with explicit AVX2/AVX-512/NEON SIMD, or offloading the overlapped spectrogram to a GPU (Vulkan/CUDA/wgpu) or SDR FPGA (BladeRF/USRP) would enable real-time operation on low-power ARM boards or simultaneous multi-antenna diversity combining.

4. **Multi-Antenna Coherent Spatial Combining / Beamforming**
   - With a phase-coherent 2- or 4-channel SDR (e.g., USRP B210, BladeRF 2.0 2×2, KrakenSDR — note KrakenSDR is RTL-based so limited in sample rate), estimating per-antenna complex weights on the residual carrier enables MRC (Maximum Ratio Combining, +3 dB per doubling of antennas) or null-steering against colliding aircraft!

5. **Non-Coherent Fallback & Extended Mode-S Support**
   - Adding a lightweight non-coherent path for legacy non-coherent transponders (if any remain in the target airspace) or optional DF11/DF4/DF5/DF20/DF21 decoding (using a tracked ICAO whitelist from verified DF17/DF18 messages to un-XOR CRCs safely without inflating false positives).

6. **Native Resampling & Hardware Input Drivers**
   - Integrating direct SoapySDR/UHD/Airspy input and fast polyphase resampling (e.g., 10 Msps → 8 Msps for Airspy R2 or 6 Msps → 8 Msps for Airspy Mini, converting `CS16` directly to `CF32` in-process) avoids `stdin` pipe overhead and simplifies field deployment.
