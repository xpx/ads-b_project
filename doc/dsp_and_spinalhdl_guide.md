# DSP Architecture, SpinalHDL Implementation & Pipelining Guide

This guide explains how the `ads-b_project` FPGA receiver (`AdsbRxCore`) implements a `more1090`-class high-sensitivity coherent ADS-B (Mode-S DF17/DF18) receiver on 8 Msps complex I/Q streams, how the RTL is authored in SpinalHDL, and how its pipelines are structured to close `128 MHz` cleanly across four FPGA vendor families (Xilinx 7-Series, Intel Cyclone IV/V, Lattice ECP5 `-6`, and Microchip PolarFire).

---

## 1. Global Overview: Data Flow & Control Flow

### 1.1 Dual-Track Receiver Architecture

A high-sensitivity coherent ADS-B receiver must solve two conflicting workloads at the same time:

1. **Continuous Spectral Acquisition (Stages 0–2):** Must ingest every incoming 8 Msps I/Q sample without ever stalling, running an overlapped 896-point (2× sub-bin, 1,792-bin) spectrogram every 128 samples (`16 µs`) to detect weak Mode-S bursts down near the thermal noise floor and estimate their carrier frequency to `< 45 Hz`.
2. **Event-Driven Coherent Demodulation & Decoding (Stages 4–5):** Must perform heavy, variable-duration per-candidate work (2-pass carrier mixing, CORDIC phase recovery, 256-alignment sliding CRC-24, 1-/2-bit error correction, coherent correlation, subsample TOA, ICAO cache lookup, and $C/N_0$ estimation) whenever Stage 2 triggers on a burst.

**Stage 3** (`Stage3RingBuffer`) decouples the two tracks completely using an elastic 16k-sample I/Q ring buffer and a non-blocking 64-entry trigger FIFO.

```mermaid
flowchart LR
    subgraph Ingress["Ingress & Conditioning"]
        IQ["s_axis_iq<br/>32b AXI4-Stream<br/>16I + 16Q @ 8 Msps"]
        S0["Stage 0<br/>Stage0DcBlocker<br/>0 DSPs"]
    end

    subgraph FastPath["Continuous Spectral Acquisition (Never Stalls)"]
        S1["Stage 1<br/>Stage1OverlappedFft<br/>Ping-Pong + PreTwiddle + 128-pt SDF<br/>+ 8-Bank Ring + 7-Tap Combine<br/>24 DSPs"]
        S2["Stage 2<br/>Stage2PeakDetector<br/>Mag² + Mask/Spur + OS-CFAR<br/>+ 3-Hop Peak + Parabolic Freq<br/>2 DSPs"]
    end

    subgraph Elastic["Decoupling & Overrun Guard"]
        S3["Stage 3<br/>Stage3RingBuffer<br/>8k×64b IQ Ring + 64×72b Trig FIFO<br/>0 DSPs"]
    end

    subgraph EventPath["Event-Driven Coherent Demod & Decode"]
        S4["Stage 4<br/>Stage4Demod<br/>2-Pass NCO Mixer + CORDIC atan2<br/>+ Manchester MF + Running S_dc<br/>4 DSPs"]
        S5["Stage 5<br/>Stage5Decoder + Cuckoo2SlotCorrector<br/>Overlapped Sliding CRC-24 + Soft Gate<br/>+ 2-Way ICAO Cache + TOA + C/N0<br/>0 DSPs"]
        S6["Stage 6a<br/>Stage6aFrameSerializer<br/>256b (8×32b) AXI4-Stream + Skid<br/>0 DSPs"]
    end

    CSR["AdsbCsrSlave<br/>s_axil_ctrl (32b AXI4-Lite)"]

    IQ -->|"Stream (ready/valid)"| S0
    S0 -->|"Stream (100% ready @ 8 Msps)"| S1
    S0 -.->|"Tap on outIq.fire"| S3
    S1 -->|"Monotonic bins 0..1791"| S2
    S2 -->|"Flow (valid only, drop on full)"| S3
    S3 -->|"start / dispatch / rdIq / abort"| S4
    S4 -->|"jobStart / mfM,Llr,Sdc / pass2Done"| S5
    S5 -->|"Flow (valid only, drop on full)"| S6
    S6 -->|"Stream(Fragment(32b)) + tlast"| OUT["Host / Stage 6b Shell"]

    CSR -.->|"AdsbCsrConfig + softReset"| S0
    CSR -.->|"AdsbCsrConfig"| S2
    CSR -.->|"AdsbCsrConfig"| S5
    S2 -.->|"noiseFloorU36"| CSR
    S3 -.->|"sampleCnt + drop/overrun pulses"| CSR
    S6 -.->|"frameOut/Drop pulses"| CSR
```

### 1.2 Control Flow, Backpressure & Safety Contracts

The top-level component [`AdsbRxCore`](../hw/spinal/core/AdsbRxCore.scala) enforces strict handshaking boundaries between stages so that downstream congestion can never corrupt real-time sample capture:

| Boundary | SpinalHDL Type / Signals | Backpressure? | Overflow / Stall Policy |
| :--- | :--- | :---: | :--- |
| Host/Shell → Stage 0 | `s_axis_iq_*` → `Stream(ComplexSInt(16))` | Yes (`tready`) | `tready` stays high 100% of the time at 8 Msps (`16` clocks/sample); any `tvalid && !tready` pulses `iqOverflowPulse` (sticky `flagIqOvf` in CSR + frame flags). |
| Stage 0 → Stage 1 | `Stream(ComplexSInt(16))` | Yes | Stage 1 only deasserts `ready` if a synthetic burst exceeds 2,048 cycles/hop; Stage 3 snoops `stage0.io.outIq.fire` with zero stall capability. |
| Stage 1 → Stage 2 | `outValid`, `outBinK`, `outWinStart`, `outMagRe/Im` | No | Stage 2 consumes 1 bin/cycle in strictly monotonic order `0..1791` and completes its End-of-Hop FSM well before the next hop arrives. |
| Stage 2 → Stage 3 | `Flow(Stage2Trigger())` | **No** | Triggers arrive at most once per hop (`2,048` cycles). If the 64-entry Trigger FIFO is full, Stage 3 drops the trigger and pulses `trigFifoDropPulse`. |
| Stage 3 ↔ Stage 4 ↔ Stage 5 | `start`, `dispatch`, `abort`, `rdEn`/`rdSampleAddr`/`rdIq`, `stage4Busy` | Interlocked | Stage 3 peeks the head trigger, checks age against `sampleCnt`, dispatches when ready, and monitors live ring overrun during execution. |
| Stage 5 → Stage 6a | `Flow(Stage5Candidate())` | **No** | If Stage 6a's 32-frame BRAM FIFO lacks 8 free words, the entire frame is dropped atomically and `frameDropPulse` increments. |
| Stage 6a → Host/Shell | `m_axis_frame_*` (`Stream(Fragment(Bits(32)))`) | Yes (`tready`) | 4-entry FWFT skid FIFO absorbs 2-cycle BRAM read latency and sustains 1 beat/cycle with full AXI4-Stream backpressure. |

#### Stage 3 ↔ Stage 4 ↔ Stage 5 Execution Lifecycle

```mermaid
sequenceDiagram
    participant S2 as Stage 2 (Peak Detector)
    participant S3 as Stage 3 (Ring & Trig FIFO)
    participant S4 as Stage 4 (2-Pass Demod)
    participant S5 as Stage 5 (Sliding CRC & Post-FSM)

    S2->>S3: Flow(Stage2Trigger): startSampleCnt, freqNormQ1_31, log2NfQ8_8
    Note over S3: Push into 64×72b trigMem (drop if full)
    Note over S3: Peek head when !fifoEmpty && !downBusy
    alt age >= ringDepth - 256 (stale)
        Note over S3: Drop trigger in 1 cycle (trigStaleDropPulse)
    else age >= 1161 (all 1,160 samples in ring)
        S3->>S4: stage4Start + Stage3Dispatch (1 cyc)
        Note over S3: activeJob=1, stage4StartD1 guards 1-cyc stage4BusyReg lag
        loop Pass 1 (1,160 samples)
            S4->>S3: rdEn + rdSampleAddr
            S3-->>S4: rdIq (2-cycle BRAM latency)
        end
        Note over S4: Centered [128..1023] sum -> 16-iter CORDIC atan2 -> thetaMid
        S4->>S5: jobStart + jobDispatch
        loop Pass 2 (1,160 samples, overlapped with Stage 5!)
            S4->>S3: rdEn + rdSampleAddr
            S3-->>S4: rdIq
            S4->>S5: mfValid, mfIdx, mfM, mfLlr, mfSdc
            Note over S5: Write mMem + 8-phase sliding CRC-24 + Cuckoo ROM -> candQueueMem
        end
        S4->>S5: pass2Done (Stage 4 goes idle)
        Note over S5: 17-cyc drain (p2DonePipe) -> postFsm: Soft Gate, ICAO, Corr, TOA, Dup, C/N0
        S5->>S5: busy stays High until postFsm returns to sIdle
        S5->>S3: stage4BusyReg = RegNext(S4.busy || S5.busy)
    end
    opt Live Overrun during Pass 1/2 (sampleCnt - activeStartCnt >= ringDepth)
        S3->>S4: stage4Abort (ringOverrunPulse)
        S4->>S5: jobAbort (clears pipelines & aborts postFsm)
    end
```

#### Reset & Control-Plane Isolation

- **Zero async resets inside `AdsbRxCore`:** The core uses a single synchronous active-low `aresetn` on the `128 MHz` `aclk` domain ([`AdsbSpinalConfig`](../hw/spinal/core/AdsbRxConfig.scala)).
- **Per-stage reset fanout isolation:** [`AdsbRxCore.scala`](../hw/spinal/core/AdsbRxCore.scala) creates 7 dedicated registered reset domains (`stageCds(0..6)`) and 7 registered `softReset` buffers (`srStage0..srStage6`), each annotated with `.addAttribute("keep")` and marked `.setSynchronousWith(...)`. This breaks chip-wide high-fanout local-set/reset (`LSR`) trees that otherwise limit `Fmax` on ECP5 and Cyclone IV.
- **AXI4-Lite CSR (`AdsbCsrSlave`):** Optional via `cfg.withAxilCsr` (`true` by default; tying AXI4-Lite valid inputs to `0` runs standalone with bit-exact `RuntimeCsr()` power-on defaults). Wide live status registers (`sampleCnt` 48-bit at `0x40`/`0x44`, `noiseFloorU36` 36-bit at `0x48`/`0x4C`) atomically latch their upper bits in `latchBoot` when the low 32-bit word is read. Sticky W1C overflow flags (`0x20`) are exported to Stage 6a and embedded in every output frame's `flags[15:0]`.

### 1.3 Timing & Resource Budget (`128 MHz` Universal Baseline)

At $f_s = 8\text{ Msps}$ (`125 ns`/sample) and `aclk = 128 MHz` (`16× f_s`):
- **Hop period:** `128 samples = 16 µs = 2,048 clock cycles`.
- **Stage 1 hop time:** `1,792` zero-bubble stream cycles (`14 × 128`) + `11` pre-twiddle cycles + `159` retimed SDF cycles + `3` boundary/write cycles = **`1,965` cycles** (`83` cycles of slack every hop).
- **Stage 4+5 overlapped decode:** `1,160` (Pass 1) + `~48` (CORDIC init + 16×2 iter) + `1,160` (Pass 2, overlapped with sliding CRC-24) + `~200–450` (post-Pass-2 validation when candidates exist) ≈ **`2,400–2,850` cycles (`18.8–22.3 µs`)** vs. the `32 µs` minimum 1D temporal-peak spacing.

| Stage | Module | Signed `≤18×18` DSPs | Hard BRAM (`SdpBram` / BlackBox ROM) | Distributed LUTRAM / MLAB |
| :--- | :--- | :---: | :--- | :--- |
| **0** | `Stage0DcBlocker` | 0 | — | — |
| **1** | `Stage1OverlappedFft` | **24** (4 pre-tw + 8 SDF + 12 combine) | `pingPongMem` (`256×32b`), `preRom` (`512×18b` TDP), `banks[0..7]` (`8 × 2048×36b`) | SDF `delay=64` (`64×36b`), `delay=32` (`32×36b`) |
| **2** | `Stage2PeakDetector` | **2** (`I² + Q²`) | `spurMem` (`2048×18b`) | `histMem` (`128×11b`, 74 bins used) |
| **3** | `Stage3RingBuffer` | 0 | `ringMem` (`8192×64b` default), `trigMem` (`64×72b`) | — |
| **4** | `Stage4Demod` | **4** (shared `ComplexMul18`) | `ncoRom` (`1024×18b` TDP), `rDelayMem` (`1024×18b`) | — |
| **5** | `Stage5Decoder` + `Cuckoo2SlotCorrector` | 0 | `rom0/rom1` (`2 × 2048×54b`), `mMem` (`2048×21b`), `icaoCacheMem` (`512×36b`) | `phaseStateMem` (`8×159b`), `candQueueMem` (`16×217b`), `dupMem` (`8×160b`) |
| **6a** | `Stage6aFrameSerializer` | 0 | `fifoMem` (`256×33b`, 32 frames × 8 beats) | — |
| **Total** | **`AdsbRxCore`** | **30** | **~45–48 BRAM36 / 89–91 EBR18 / 172–177 M9K** | 6 small LUTRAM arrays |

---

## 2. Stage-by-Stage DSP Architecture

Every datapath signal enforces two cross-vendor numerical invariants (verified bit-for-bit against `sim/golden_model/`):
1. **Symmetric signed saturation** to $[-(2^{B-1}-1), +(2^{B-1}-1)]$ (avoiding $-2^{B-1}$ so negation never overflows and clipped bursts never wrap around).
2. **Convergent round-to-nearest-even (`roundConvergentShift`)** eliminating DC bias across cascaded FFT and filter stages.

### Stage 0: Gated Digital DC Blocker ([`Stage0DcBlocker.scala`](../hw/spinal/core/Stage0DcBlocker.scala))
- Removes residual Zero-IF LO leakage without distorting strong 0 Hz Mode-S bursts by updating its 32-bit I/Q integrators (`dcAccI`, `dcAccQ`) **only when the sample is quiet**: $|I| + |Q| < \text{dcGateThresh}$ (default `1024`).
- Uses 13-entry constant LUTs (`halfLut`, `maskLut`, `accMaxLut`, `accMinLut`) indexed by clamped `dcAlphaShift` (`0..12`, default `12`) so changing the tracking time constant requires zero runtime variable-power computations.
- Runs as a 6-state micro-pipelined FSM (`21.33 Msps` throughput at `128 MHz` = `2.67×` real-time headroom).

### Stage 1: Continuous 896-Point Overlapped FFT ([`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala))
Computes a 2× zero-padded 896-point DFT ($1,792$ sub-bins, $\Delta f = 8\text{ MHz}/1792 = 4,464.29\text{ Hz}$) updated every 128 samples ($85.7\%$ overlap) by factoring the 7-hop sum into 14 zero-bubble passes through a single 128-point engine:

$$X_{\text{ZP-1792}}[14q + p] = \sum_{b=0}^{6} W_{14}^{bp} \left( \sum_{n=0}^{127} x_{m-6+b}[n]\, W_{1792}^{np}\, W_{128}^{nq} \right), \quad p \in \{0..13\},\; q \in \{0..127\}$$

1. **Ping-Pong Input Buffer (`256×32b`):** Captures the next 128 I/Q samples into one half while replaying the previous 128-sample block 14 times (`p = 0..13`, `n = 0..127`) back-to-back with zero bubbles.
2. **Pre-Twiddle Generator ($W_{1792}^{np}$):** A phase accumulator $\phi \leftarrow (\phi + p) \bmod 1792$ indexes a single `512×18b` quarter-wave True-Dual-Port ROM (`pretwiddle_qwave.hex`) at `rem` and `448 - rem` simultaneously, reconstructing $(\cos, -\sin)$ via quadrant sign-flips before a 4-DSP `ComplexMul18(16, 18, shift=16, outBits=18)` (`Q1.15 × Q1.17 → Q2.16`).
3. **128-pt Radix-$2^2$ DIF SDF FFT (`Stage1SdfFft128`):** Decomposed as $128 = 4^3 \times 2$ (3 Radix-$2^2$ pairs + 1 trailing Radix-2). Only two stages need full complex multipliers ($W_{128}$ and $W_{32}$, 4 DSPs each = **8 DSPs**); $W_8$ multiplies by $\sqrt{2}/2 \approx 92682/2^{17}$ using a **0-DSP** shift-add tree (`CsdMulInvSqrt2`). Six of the seven butterflies scale by `÷2` with convergent rounding, keeping internal values strictly `Q2.16` (18-bit signed) with `< 0.01 dB` noise-figure loss.
4. **8-Bank Natural-Order Ring (`8 × 2048×36b`):** Writing the current hop into bank `m mod 8` at address `14 * bitrev7(q) + p` **absorbs both bit-reversal and 14-way de-interleaving for free**. Simultaneously, the combiner streams `rdAddr = 0..1791` out of the other 7 completed banks through a 7-to-7 cyclic barrel rotator so tap `0` is always oldest and tap `6` is newest.
5. **Conjugate / Anti-Conjugate 7-Tap Combiner (12 DSPs):** Exploiting $W_{14}^{(7-b)p} = (-1)^p (W_{14}^{bp})^*$ pairs taps $(b, 7-b)$ for $b \in \{1,2,3\}$:
   - Pre-adders form `(a ± s_p c) >>> 1` with convergent rounding so multiplier inputs stay strictly `≤ 18` bits (preventing 19-bit 2× DSP splits).
   - 12 `DspMul18(18, 18)` slices compute all 6 paired taps, summed with delayed `taps(0)` in a 3-stage 39-bit binary adder tree, rounded/saturated from `Q5.16` (21b) to `Q4.14` (18b, `combineMagShift = 2`) for Stage 2.

### Stage 2: Masked 1D Peak Detector, CW Spur Blanker, OS-CFAR & Parabolic Freq ([`Stage2PeakDetector.scala`](../hw/spinal/core/Stage2PeakDetector.scala))
- **Streaming $|X|^2$ & Zero Spectrum BRAM:** Two `DspMul18(18, 18)` slices compute exact 36-bit $P[k] = I^2 + Q^2$. Because Stage 1 emits bins monotonically `0..1791`, Stage 2 tracks the argmax triplet `(P[k-1], P[k], P[k+1])` with just 3 registers plus saved boundary bins `0`, `1`, and `1791` for circular wraparound.
- **Mode-S Band Mask, DC Notch & Persistent CW Spur Blanker:** Restricts search to `±modesHalfBwBins` (default `±246` sub-bins ≈ `±1.1 MHz`) shifted by `loOffsetBin`, optionally notches `±dcNotchHalfBins`, and tracks per-bin slow background power in `spurMem` (`2048×18b` compressed as unsigned floating **`E6M12`**). On hop 1, `spurCodeD3` virtually seeds every bin with `packE6m12(hop0 noiseFloor)` — zero initialization stall cycles.
- **0-DSP Burst-Immune OS-CFAR Noise Floor:** Accumulates a 74-bin half-octave histogram (`CLZ` + next-MSB bit) over the flat passband (`|bin| ≤ 672`) in distributed LUTRAM (`histMem`). At end-of-hop, `eohFsm` scans the 74 bins (clearing as it scans), interpolates the median via `FractionalRestoringDiv(16, 15)`, scales by $181/128 \approx 1/\ln 2$ via a 2-stage shift-add tree (0 DSPs), and updates a burst-gated leaky accumulator (frozen whenever `finBestP0 > preThreshU36` so ADS-B bursts never inflate $N_0$).
- **3-Hop Temporal Peak & Bias-Corrected Parabolic Frequency:** Keeps a 3-hop history `(h0, h1, h2)` and triggers on `h1` when it exceeds `detThreshU36`, is a local time maximum (`h1.p0 >= h0.p0 && h1.p0 > h2.p0`), and meets `minPersistHops`. Raw $|X|^2$ parabolic offset $\hat{\delta} = (P_{k-1} - P_{k+1}) / (2(P_{k-1} - 2P_k + P_{k+1}))$ is computed with `FractionalRestoringDiv(37, 15)`, linearized through a 33-entry Q1.15 bias-correction LUT (`parabolicBiasLutQ15`, reducing residual frequency bias from ~350 Hz to `< 45 Hz`), and scaled exactly by `/7` (`IntegerRestoringDiv(26, 3)` + remainder lookup) into normalized frequency `freqNormQ1_31`.

### Stage 3: Elastic IQ Ring Buffer & Safe Trigger FIFO ([`Stage3RingBuffer.scala`](../hw/spinal/core/Stage3RingBuffer.scala))
- **64-Bit Packed Ring Buffer:** Pairs consecutive even/odd 32-bit I/Q samples into 64-bit words in `ringMem` (`8192×64b` for `16,384` samples = `2.05 ms`, cutting M10K/LSRAM waste vs. naive 32-bit packing). A free-running 48-bit `sampleCnt` increments strictly on accepted post-Stage-0 samples.
- **Trigger FIFO & Overwrite Guards:** `trigMem` (`64×72b`) packs `{startLow20, freqNormQ1_31, log2NfQ8_8}`. Before dispatching, Stage 3 computes `age = (sampleCnt - startLow20) mod 2^20`, drops stale triggers (`age >= ringDepth - 256`), waits until all `1,160` samples are resident (`age >= 1161`), reconstructs the full 48-bit `startSampleCnt`, and watches `liveAgeReg >= ringDepth` throughout Stage 4 Pass 1/2 to assert `stage4Abort` if the ring ever wraps.

### Stage 4: 2-Pass Coherent Mixer, CORDIC Phase Sync & Manchester MF ([`Stage4Demod.scala`](../hw/spinal/core/Stage4Demod.scala))
Reads `1,160` samples (`896` payload + `±128` timing uncertainty + `8` margin) twice through a **single shared** 28-bit DDS (`1024×18b` quarter-wave TDP ROM `nco_qwave.hex`, `0.03 Hz` step) and **single shared** 4-DSP `ComplexMul18`:
- **Pass 1:** Mixes with $\phi_0 = 0$ (pre-biased by `+32768` so `phaseAcc[27:16]` is rounded with zero extra adder) and accumulates complex baseband energy strictly over the **centered 896 samples `[128..1023]`** into 28-bit `zRe`/`zIm`. Centering references the phase estimate to the payload midpoint, halving worst-case residual frequency-error loss.
- **CORDIC `atan2`:** CLZ-normalizes `(zRe, zIm)` to 22-bit signed, pre-rotates into the right half-plane, and runs 16 shift-add iterations (0 DSPs) to extract $\hat{\theta}_{\text{mid}}$.
- **Pass 2:** Re-reads the same `1,160` samples with $\phi_0 = \hat{\theta}_{\text{mid}}$ (eliminating both a second complex multiplier and a 2-BRAM baseband buffer). The coherent real part $r[n]$ feeds:
  1. A 0-DSP **Manchester Matched Filter**: $m[n] = \sum_{k=0}^{3} r[n+k] - \sum_{k=4}^{7} r[n+k]$ (21-bit signed `mfM`) and 16-bit soft magnitude `mfLlr = satUnsigned(|m| >> 4, 16)`.
  2. A 0-DSP **running 896-sample carrier sum** $S_{dc}(\tau)$ using `rDelayMem` (`1024×18b`) to subtract $r[n - 896]$ as $r[n]$ enters.

### Stage 5: Overlapped Sliding CRC-24, 2-Slot Cuckoo ROM & Validation ([`Stage5Decoder.scala`](../hw/spinal/core/Stage5Decoder.scala), [`CrcCorrector.scala`](../hw/spinal/core/CrcCorrector.scala))
- **Overlapped 8-Phase Incremental Sliding CRC-24:** As Stage 4 Pass 2 streams `mfM[0..1152]`, Stage 5 stores `mfM` in `mMem` (`2048×21b`) and simultaneously updates 8 independent bit-clock phases (`idx mod 8`) stored in `phaseStateMem` (`8×159b` LUTRAM: `112b` shift reg + `24b` LFSR + `23b` running LLR sum):
  $$S(o+1) = \text{LFSR\_step}(S(o), b_{\text{in}}) \oplus \big(b_{\text{out}} \cdot (x^{112} \bmod G(x))\big)$$
  Over the final 256 alignments (`idx ∈ [889..1144]`, `tau ∈ [1..256]`), syndromes stream straight into the CRC corrector with zero wait time.
- **2-Slot Static Cuckoo ROM (`Cuckoo2SlotCorrector`):** Stores all `6,328` single- and double-bit syndromes (`112 + C(112,2)`) across two `2048×54b` ROM banks (`cuckoo_t0.hex`, `cuckoo_t1.hex`, 2×27-bit slots/word = `8,192` slots, `77.2%` load). Two bijective $\text{GF}(2)^{24}$ XOR-shift-rotate hashes (`hash0`, `hash1`) produce `(11b addr, 13b tag)`; checking all 4 slots in parallel guarantees **zero false tag collisions** in a fixed 5-cycle lookup.
- **Post-Pass-2 Validation (`postFsm`, 0 DSPs):** Processes queued DF17/DF18 structural candidates in `candQueueMem` (`16×217b`):
  1. **Soft-Magnitude Gate:** For 2-bit fixes, requires both flipped bits' LLRs to sit below `softGateCoeff * (sumLlr >> 7) / 128` (computed via 8-cycle shift-add overlapped with `mMem` reads).
  2. **2-Way Set-Associative pLRU ICAO Cache (`512×36b` = 1,024 aircraft):** Flags `icaoHit` (and optionally gates 2-bit fixes via `requireIcaoHit2Bit`); updated only on `0/1`-bit decodes.
  3. **112-Bit Coherent Correlation & Subsample TOA:** Computes $R(\tau) = \sum_{i=0}^{111} \hat{d}_i m[\tau + 8i]$ (pure add/sub, 0 multipliers) to rank candidates (`0-bit > 1-bit > 2-bit`, then highest $R(\tau)$). For the winner, evaluates $R(\tau - 1)$ and $R(\tau + 1)$ and runs `FractionalRestoringDiv(31, 16)` for parabolic subsample TOA (`UQ48.16`).
  4. **Duplicate Suppression & 0-DSP PWL $C/N_0$:** Checks an 8-entry circular table (`dupMem`) within `dupSuppressSamples` (`960` default), then computes $C/N_0$ in signed `Q8.8` dB-Hz via 16-segment piecewise-linear $\log_2(|S_{dc}|)$ (`mul9x8Lut`), exact binary-decomposed $10\log_{10}$ (`49321 = 2^15 + 2^14 + 2^7 + 2^5 + 2^3 + 1`), and compile-time calibration offset `cfg.cn0CalQ8_8`.

### Stage 6a: Portable Frame Serializer ([`Stage6aFrameSerializer.scala`](../hw/spinal/core/Stage6aFrameSerializer.scala))
Packs every validated frame into an exact 8-beat × 32-bit (256-bit) AXI4-Stream packet (`payload[111:0]`, `flags[15:0]`, `toa_uq48_16[63:0]`, `freq_norm_q1_31[31:0]`, `cn0_dbhz_q8_8[15:0]`, `seq_num[15:0]`, with `tlast` on beat 7), buffered in a 32-frame (`256×33b`) `SdpBram` FIFO and drained through a 4-entry FWFT skid FIFO.

---

## 3. How the SpinalHDL Is Written

### 3.1 Build System & Reproducible Verilog-2005 Emission

The SpinalHDL project lives in [`hw/spinal/`](../hw/spinal/) and is built with **Mill** (`Scala 2.13.15`, `SpinalHDL 1.15.1`, and `spinalhdl-idsl-plugin` in [`build.mill`](../hw/spinal/build.mill)).

[`AdsbSpinalConfig`](../hw/spinal/core/AdsbRxConfig.scala) standardizes code generation across every synthesis tool:

```scala
SpinalConfig(
  mode = Verilog,
  targetDirectory = targetDir,
  globalPrefix = "adsb_",
  inlineRom = false,
  oneFilePerComponent = false,
  headerWithDate = false,
  anonymSignalPrefix = "tmp",
  defaultClockDomainFrequency = FixedFrequency(128 MHz),
  defaultConfigForClockDomains = ClockDomainConfig(
    clockEdge = RISING,
    resetKind = SYNC,
    resetActiveLevel = LOW,
  ),
)
```

Key design choices visible here:
- `headerWithDate = false` + deterministic [`RomGenerator`](../hw/spinal/dsp/RomGenerator.scala) make [`AdsbRxCoreGen`](../hw/spinal/core/AdsbRxCore.scala) emit byte-for-byte reproducible `AdsbRxCore.v`, `.hex` tables, and a SHA-256 `manifest.json` matching the Python golden model (`sim/golden_model/export.py`).
- `globalPrefix = "adsb_"` avoids module name collisions when embedded inside third-party vendor shells (such as the Nuand bladeRF top-level).
- `resetKind = SYNC, resetActiveLevel = LOW` enforces the zero-async-reset policy globally.

### 3.2 Three-Tier FPGA Reset Discipline

Instead of putting every register on a global reset tree (which bloats routing and blocks hard DSP/BRAM register packing), the codebase splits registers into **three explicit tiers**:

1. **Sync-Reset Control & FSM Registers** (`RegInit(...)` in the stage's `stageCds(i)` domain): Only valid shift pipes, FSM state registers, FIFO pointers, counters, and CSR configuration registers receive synchronous reset.
2. **`BOOT`-Domain Datapath Registers** (`new ClockingArea(bootCd)`): [`FixedPointOps.bootClockDomain`](../hw/spinal/dsp/FixedPointOps.scala) derives a clock domain on the same clock wire with `resetKind = BOOT`. Registers inside `bootArea` emit FPGA power-on `initial` values (`reg foo = 0;`) and **zero reset muxes**, keeping simulation deterministic while eliminating thousands of reset-net fanout endpoints:
   ```scala
   def bootClockDomain(cd: ClockDomain): ClockDomain =
     ClockDomain(
       clock = cd.clock,
       frequency = cd.frequency,
       config = ClockDomainConfig(clockEdge = RISING, resetKind = BOOT),
     )
   ```
3. **Strictly Reset-Free Hard-Block Registers** (`RegNext(x)` with **no** `init`): Used inside [`DspMul18`](../hw/spinal/dsp/DspLeaves.scala) (A/B/M pipeline regs), [`ComplexMul18`](../hw/spinal/dsp/DspLeaves.scala), [`SdpBram`](../hw/spinal/dsp/BramWrappers.scala) (`DO_REG`), and [`SdfBf2Stage`](../hw/spinal/core/Stage1OverlappedFft.scala) delay lines so Vivado, Quartus, Yosys/nextpnr-ecp5, and Synplify absorb them directly into hard DSP slices, BRAM output latches, and SRL/MLAB primitives.

### 3.3 Functional Scala Metaprogramming & Compile-Time Invariants

SpinalHDL lets the project use Scala's type system and functional constructs to enforce hardware constraints at elaboration time rather than discovering synthesis bugs later:

- **Compile-time parameter guards:** [`AdsbRxConfig`](../hw/spinal/core/AdsbRxConfig.scala) validates power-of-2 depths (`require(isPow2(ringDepth) && ringDepth >= 4096)`) and computes `cn0CalQ8_8` once at elaboration time using `Math.log10` / `Math.rint`. [`DspMul18`](../hw/spinal/dsp/DspLeaves.scala) enforces `require(aWidth <= 18 && bWidth <= 18)` so no accidental 19-bit operand can ever silently split into two DSP blocks.
- **Pure combinational helper builders:** [`FixedPointOps`](../hw/spinal/dsp/FixedPointOps.scala) defines stateless Scala functions that emit hardware graphs (`satSigned`, `roundConvergentShift`, recursive binary-tree `clzUInt`, `mul9x8Lut`, `log2ToDbQ8_8`), leaving callers in full control of where pipeline registers sit. For example, `satSigned` avoids carry chains completely by inspecting sign/upper bits with pure LUT logic (`posOvf = !x.msb && upper.orR`, `negOvf = x.msb && (!upper.andR || !lowBits.orR)`).
- **Zero-DSP constant decomposition:** Constants like $\sqrt{2}/2$ (`CsdMulInvSqrt2`), $181/128$ (Stage 2 median-to-mean), and $10/\log_2(10)$ (`49321` in `log2ToDbQ8_8` / Stage 5) are explicitly expanded into shift-add trees in Scala so synthesis tools never burn hard DSP blocks on low-rate or small-operand math.
- **Compile-time polymorphism via Scala traits:** [`Stage5Decoder`](../hw/spinal/core/Stage5Decoder.scala) accepts a factory function `correctorFactory: AdsbRxConfig => CrcCorrector = c => new Cuckoo2SlotCorrector(c)` against [`trait CrcCorrector`](../hw/spinal/core/CrcCorrector.scala), allowing alternative CRC correctors (e.g., Soft Chase-2/3) to be swapped without modifying Stage 5's pipeline.

### 3.4 Portable Memory & `$readmemh` BlackBox Pattern

Memory inference is the #1 source of cross-vendor FPGA portability failures. [`BramWrappers.scala`](../hw/spinal/dsp/BramWrappers.scala) standardizes all memories into three clean templates:

1. **Generic Block RAM (`SdpBram[T <: Data]`):** Enforces power-of-2 depth, `readUnderWrite = dontCare` (required by Yosys/ECP5 and Quartus M9K/M10K), attaches all three vendor pragmas simultaneously, and places a reset-free `RegNext` on `rdRaw` to infer hard `DO_REG`:
   ```scala
   val mem = Mem(dataType(), depth)
   mem.addAttribute("ram_style", "block")        // Vivado & Yosys
   mem.addAttribute("ramstyle", "no_rw_check")   // Quartus M10K / M9K
   mem.addAttribute("syn_ramstyle", "block_ram") // Libero / Synplify Pro
   val rdRaw = mem.readSync(io.rdAddr, enable = io.rdEn, readUnderWrite = dontCare)
   io.rdData := RegNext(rdRaw) // 2-cycle total latency, hard DO_REG packing
   ```
2. **Distributed LUTRAM / MLAB (`Mem` with `distributed` + `MLAB` attributes):** Used for small, wide, or single-cycle tables (`histMem`, `phaseStateMem`, `candQueueMem`, `dupMem`, and SDF `delay >= 32` shift lines) to eliminate massive flip-flop crossbars without spending full BRAM tiles.
3. **Verilog `$readmemh` ROM `BlackBox` wrappers:** Rather than letting SpinalHDL emit tool-fragile `.bin` `$readmemb` files, static BRAM ROMs use tiny leaf Verilog modules ([`rom_sdp_hex.v`](../hw/spinal/dsp/verilog/rom_sdp_hex.v), [`rom_tdp_hex.v`](../hw/spinal/dsp/verilog/rom_tdp_hex.v), [`cuckoo_rom_bank.v`](../hw/spinal/dsp/verilog/cuckoo_rom_bank.v)) wrapped as SpinalHDL `BlackBox`es (`RomTdpHexBlackBox`, `CuckooRomBankBlackBox`). Small LUT ROMs (`sdfTwiddleRom`, `parabolicBiasLutQ15`, `cordicAtanU28`, `pwlLog2Lut`, `combineCoeffs`) are elaborated directly as Scala `Vec(...)` constant MUXes.

### 3.5 One-Hot `StateMachine` Idiom

Complex sequential controllers in Stages 2, 4, and 5 use `spinal.lib.fsm.StateMachine` configured with `setEncoding(binaryOneHot)` (minimizing next-state decode depth on 4-LUT FPGAs) and a single trailing `always` block handling `softReset` (and `abort` in Stages 4/5):

```scala
val fsm = new StateMachine {
  setEncoding(binaryOneHot)
  val sIdle = new State with EntryPoint
  // ... pipelined single-carry-per-cycle states ...
  always {
    when(io.softReset || io.abort) {
      readEnReg := False
      goto(sIdle)
    }
  }
}
```

---

## 4. Pipelining Deep-Dive (`128 MHz` on 4-LUT Fabrics)

Closing `128 MHz` (`7.8125 ns` period) on **4-LUT FPGAs** like Lattice ECP5 `-6` (`nextpnr-ecp5`) and Intel Cyclone IV E `-8` is significantly harder than on 6-LUT Xilinx 7-Series: a single 36-bit adder plus a 4-way mux or saturation check easily exceeds `8–10 ns`. Throughout `hw/spinal/`, the RTL is explicitly architected around **one carry chain (or one narrow LUT level) per clock cycle** and **zero combinational cones in front of hard BRAM/DPRAM pins**.

### 4.1 Master Pipeline Latency & Alignment Map

Every streaming datapath in the core uses **explicit fixed-latency valid and metadata shift pipes** (never ad-hoc handshake stalls mid-pipeline), keeping data and control aligned cycle-for-cycle:

| Sub-Pipeline | File | Latency (cycles) | Alignment Mechanism |
| :--- | :--- | :---: | :--- |
| **Stage 0 DC Blocker** | [`Stage0DcBlocker.scala`](../hw/spinal/core/Stage0DcBlocker.scala) | 6 cyc/sample | 6-state micro-pipelined FSM (`state = 0..5`) |
| **Stage 1 Ping-Pong Read** | [`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala) | 2 | `ppValD1..D2`, `ppMeta.{pD1..D2, nZeroD1..D2}` |
| **Stage 1 Pre-Twiddle + Mix** | [`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala) | 11 | `ptValPipe(0..10)`, `ptIqD1..D6`, `ptAddrBoot.quadD4..D7` |
| **Stage 1 128-pt SDF FFT** | [`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala) | 159 | Per-BF `outValPipe(delay+2)`, `vW128/vW32/vW8Pipe` (6 cyc each) |
| **Stage 1 7-Tap Combiner** | [`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala) | 15 | `combValPipe(0..14)`, `kPipe(0..14)`, `wsPipe(0..14)`, `z0D4` |
| **Stage 2 Streaming Capture** | [`Stage2PeakDetector.scala`](../hw/spinal/core/Stage2PeakDetector.scala) | 5 (+7 spur wb) | `vD1..vD5`, `kD1..kD5`, `spurWrEnD4..D12` |
| **Stage 3 Ring Read / Trig Peek** | [`Stage3RingBuffer.scala`](../hw/spinal/core/Stage3RingBuffer.scala) | 2 (ring) / 7 (peek) | `rdOddD2` aligned with `ringMem`; `peekState(0..6)` |
| **Stage 4 Ring → NCO → Mixer** | [`Stage4Demod.scala`](../hw/spinal/core/Stage4Demod.scala) | 9 (+3 MF) | `pipeVal(0..8)`, `pipeP2.{p2, idx}(0..8)`, `iqD3..D4` |
| **Stage 5 Streaming Front-End** | [`Stage5Decoder.scala`](../hw/spinal/core/Stage5Decoder.scala) | 6 (stream) + 9 (CRC) | `sValD1..D6`, `corrValPipe(0..8)`, `c*Pipe(0..5)`, `p2DonePipe(0..16)` |
| **Stage 5 Cuckoo Corrector** | [`CrcCorrector.scala`](../hw/spinal/core/CrcCorrector.scala) | 5 | `enReg`, `meta.{t0D1..D3, t1D1..D3, nzD1..D3}`, `matchReg`, `outReg` |
| **Stage 6a Frame Egress** | [`Stage6aFrameSerializer.scala`](../hw/spinal/core/Stage6aFrameSerializer.scala) | 2 (BRAM) + skid | `rdPipe1..2` + `skidCount + inFlight < 4` FWFT skid |

```mermaid
flowchart LR
    subgraph S1["Stage 1 Continuous Hop Pipeline"]
        PP["Ping-Pong<br/>2 cyc"] --> PT["Pre-Twiddle<br/>11 cyc<br/>(3 addr + 2 ROM + 1 quad + 5 cmul)"]
        PT --> SDF["128-pt SDF FFT<br/>159 cyc<br/>(retimed BF64..BF1 + W128/32/8)"]
        SDF --> BWR["Bank Wr Reg<br/>1 cyc"]
        BWR -.->|"Next hop (8-bank ring)"| COMB["7-Tap Combine<br/>15 cyc<br/>(2 BRAM + 2 rot + 2 pre + 2 mul + 3 add + 4 rnd/sat)"]
    end

    subgraph S2["Stage 2 Streaming"]
        COMB --> MAG["Mag² + Masks<br/>5 cyc"]
        MAG --> PK["1D Peak + Hist<br/>(2-cyc fwd)"]
        MAG --> SPUR["Spur E6M12 WB<br/>+7 cyc (D4..D12)"]
    end
```

### 4.2 Technique 1: Hard-Block Pipeline Absorption & Direct-Registered Memory Ports

#### `DspMul18` (2 cyc) and `ComplexMul18` (5 cyc)
In [`DspLeaves.scala`](../hw/spinal/dsp/DspLeaves.scala), `DspMul18` inserts reset-free input (`aReg`, `bReg`) and product (`mReg`) registers so every vendor maps the entire block into a single hard DSP slice. `ComplexMul18` then splits the post-processing into **three single-operation pipeline stages** instead of one deep combinational cone:

- **Cycles 1–2:** 4× `DspMul18` (A/B regs → M product regs).
- **Cycle 3 (`reRawReg`, `imRawReg`):** Pure 2-input post-adder (`RR - II`, `RI + IR`).
- **Cycle 4 (`rePReg`, `imPReg`):** Constant half-LSB bias injection (`+ half`), separating the rounding carry from both the 38-bit post-adder *and* saturation.
- **Cycle 5 (`io.res`):** Zero-carry tie-to-even bit clear + zero-carry `satSigned`.

#### Direct-Registered BRAM & LUTRAM Input Ports
Across all stages, comments note critical paths cut from `8–11 ns` down to `~3 ns` by placing dedicated flip-flops directly in front of hard memory pins (`wrEn`, `wrAddr`, `wrData`, `rdEn`, `rdAddr`):
- **Stage 1 (`bankWrBoot`):** Registers `wrBankR`, `wrAddrR = 14*bitrev7(q) + p`, and `wrDataR` before fanning out to 8 `SdpBram` banks (32× `DP16KD` on ECP5).
- **Stage 2 (`histRdAddrR`, `histArea.wr1*`):** Drives `histMem` read/write addresses and data directly from FFs.
- **Stage 3 (`trigWrBoot`, `trigRdAddrR`):** Registers `trigMem` write/read pins directly in front of BRAM, with `wrPtr` advancing on `trigWrEnR`.
- **Stage 5 (`mRdAddrR`, `icaoPortBoot`, `phaseWrBoot`, `candWrBoot`):** Eliminates combinational address/mux cones in front of `mMem`, `icaoCacheMem`, `phaseStateMem`, and the 217-bit `candQueueMem`.
- **Stage 6a (`fifoWrBoot` + `wrPtrCommit`):** Registers `fifoMem` write pins and delays the read-visible `wrPtrCommit` by 1 cycle so the read side never races an in-flight registered write.

### 4.3 Technique 2: Feedback-Loop Retiming & RAW-Hazard Elimination

Standard pipelining is easy on feedforward paths; the hardest parts of a streaming DSP core are **stateful feedback loops** and **read-modify-write (RMW) memories**. Four distinct solutions appear in this codebase:

1. **Retimed SDF Butterfly `1 + (delay - 1)` Loop Split ([`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala#L98-L168)):**
   A naive Radix-2 SDF butterfly computes `diff = srOut - in`, then runs convergent `÷2` rounding (`+1` carry chain), then writes into a `delay`-element shift register — putting **two serial 19-bit carry chains** in one cycle. For `delay >= 2`, `SdfBf2Stage` retimes the loop by registering the raw 19-bit `sumRaw`/`difRaw` on Cycle 0, then running `postScale` on Cycle 1 into a shortened **`delay - 1`** shift register. Total feedback latency remains **exactly `delay` cycles**, while each cycle has only one carry chain. For `delay >= 32`, a **parallel `rdPtr` initialized to `2`** increments alongside `ptr` (`0`), eliminating the `ptr + 1` address adder ahead of the circular LUTRAM! (For `delay == 1` with `scaleDiv2`, `useRetimedBf1` stores raw 19-bit `difRaw` and pushes `postScale` into the trailing output stage.)

2. **2-Stage Write Forwarding with Parallel `+1` on OS-CFAR Histogram ([`Stage2PeakDetector.scala`](../hw/spinal/core/Stage2PeakDetector.scala#L269-L292)):**
   `histMem` updates 1 bin every clock cycle during the 1,792-bin stream, but its read is synchronous (`readSync`) and its write port is registered (`wr1Addr`/`wr1Data`), creating a **2-cycle Read-After-Write (RAW) window** when consecutive FFT bins land in the same half-octave power bucket. Stage 2 resolves this cleanly with two forwarding comparators (`histFwd1`, `histFwd2`) and computes `+1` **in parallel** with the forwarding muxes:
   ```scala
   val histFwd1    = histWr1En && (histArea.wr1Addr === spurPipeBoot.pBucketD7)
   val histFwd2    = histWr2En && (histArea.wr2Addr === spurPipeBoot.pBucketD7)
   val histIncData = Mux(
     histFwd1, histArea.wr1Data + U(1, 11 bits),
     Mux(histFwd2, histArea.wr2Data + U(1, 11 bits), histRdSync + U(1, 11 bits)),
   )
   ```

3. **2-Cycle Lookahead Memory Scheduling ([`Stage4Demod.scala`](../hw/spinal/core/Stage4Demod.scala#L206-L213)):**
   To subtract $r[n - 896]$ from the running $S_{dc}$ accumulator on the exact cycle `mixValid` (`pipeVal(8)`) produces $r[n]$, Stage 4 taps the pipeline **2 stages earlier** (`pipeVal(6)`, `pipeP2.idx(6)`) to issue `rDelayMem.rdEn` and `rdAddr = idx - 896`. Because `SdpBram` has 2-cycle latency, `rDelayMem.rdData` arrives aligned with `mixer.io.res.re` at `pipeVal(8)` with zero stall cycles.

4. **Phase-Interleaved Zero-RAW Pre-Read ([`Stage5Decoder.scala`](../hw/spinal/core/Stage5Decoder.scala#L246-L282)):**
   Because Stage 4 streams consecutive samples `idx = 0, 1, 2, ...` and each CRC phase is `ph = idx mod 8`, the **same phase is never accessed more than once every 8 clock cycles**. Stage 5 exploits this structural invariant by pre-reading `phaseStateMem` at Cycle 5 (`idxD5`), computing the new 159-bit word at Cycle 6 (`idxD6`), and writing it back via a registered write port (`phaseWrBoot`) on Cycle 7 — completely eliminating RAW hazards without forwarding muxes.

### 4.4 Technique 3: Breaking Wide Arithmetic Into One-Carry-Chain-Per-Cycle Stages

- **2-Stage Coarse/Fine Barrel Shifts:** A 32-to-48-bit variable barrel shifter spans 3–4 LUT levels on 4-LUT FPGAs. Stages 0, 2, and 4 all split variable shifts into two registered stages:
  - Stage 0: `coarseAccShift` / `coarseAlphaShift` (4-bit steps, 1 LUT level) → `fineShift29` / `fineShift33` (0..3-bit steps, 1 LUT level).
  - Stage 2 (`spurCodeD12` & `seedCodeE6m12`): 8-bit-step coarse slice (`exp(4 downto 3)`) → 0..7-bit fine shift (`exp(2 downto 0)`).
  - Stage 4 (CORDIC normalization `sCordicInit2b1`/`2b2`): 4-bit coarse shift → 0..3-bit fine shift.
- **2-Stage Zero-Adder 36-Bit CLZ ([`FixedPointOps.scala`](../hw/spinal/dsp/FixedPointOps.scala#L112-L156)):** `clz36Stage1` computes local 8-bit CLZs and a 5-bit `any` mask across 5 byte-aligned chunks (2 LUT levels); `clz36Stage2` priority-concatenates the 3-bit chunk index with the winning local CLZ (2 LUT levels, zero adders).
- **2-Stage 4:1 → 2:1 Cyclic Barrel Rotator ([`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala#L715-L726)):** Splits the cross-BRAM 8-to-7 bank rotator into `tapsLo`/`tapsHi` (4:1 mux on `sel(1:0)`) followed by a registered 2:1 mux on `sel(2)`.
- **3-Stage Pure 2-Input Binary Adder Tree ([`Stage1OverlappedFft.scala`](../hw/spinal/core/Stage1OverlappedFft.scala#L798-L815)):** Sums the 6 paired combiner products plus `z0` using strictly 2-input adders per stage (`accReA/B/C` → `accReAB/CZ` → `accReReg`), followed by 4 separate round/saturate stages (`rndRe24` → `combRe21` → `magRndRe` → `magRe18`).
- **2-Cycle/Bit Iterative Dividers & CORDIC:** [`FractionalRestoringDiv`](../hw/spinal/dsp/FixedPointOps.scala#L236-L314) splits each restoring division bit into `SUB` (`trial - den` registered in `diffReg`) and `COMMIT` (sign-select `remReg`/`quotReg`), closing 37-bit division at `128+ MHz`. Stage 4's CORDIC similarly splits each of its 16 iterations into `sCordicShift` (register `x >> i`, `y >> i`, `atan(i)`) and `sCordicAdd` (add/sub update).
- **Pre-Computed Negations & Biases:** Stage 4 pre-registers `±romR` and `±romComp` on Cycle 3 so Cycle 4 is a pure 4:1 quadrant MUX with zero negation carry. Stage 1 folds `+2^16` into `CsdMulInvSqrt2`'s `s1b1` leaf, and Stage 2 folds `+128` into `log2MulLo`, removing trailing rounding adders.

### 4.5 Technique 4: Control-Path Fanout & `CE`/`LSR` Pruning

On ECP5 and Cyclone IV, wide comparators feeding flip-flop Clock Enable (`CE`) or Local Set/Reset (`LSR`) pins often become the critical path rather than the datapath itself. The SpinalHDL codebase repeatedly neutralizes these paths by **pre-registering 1-bit control flags**:

- `hopGe8R` (1-bit FF replacing a 41-bit `hopIdx >= 8` comparator on Stage 1 combiner start).
- `nfNonZeroReg` (1-bit FF replacing a 36-bit OR-reduce on `noiseFloorReg` in Stage 2).
- `mulSpurEnR` / `mulPreEnR` / `mulDetEnR` (1-bit FFs pre-fetched from CSR multipliers, removing a 16:1 MUX from the `CE` of 156 bits of threshold accumulators in Stage 2).
- `p1AccEn` & `rOutValidR` (pre-registered at `pipeVal(7)` in Stage 4 to cut 11-bit range comparators off `zRe`/`zIm` `CE`).
- `bitCntIsZero(0..7)` / `bitCntIsFull(0..7)` and `inEvalD6` in Stage 5 (1-bit shadow flags avoiding 7-bit/11-bit comparators after muxing).
- `corrAccEnR` / `corrAccClrR` and the 1-cycle `sCorrStart` trampoline in Stage 5 (decoupling the 28-bit correlation accumulator `CE`/`LSR` from multi-state FSM branches).
- **Cross-stage busy interlock (`AdsbRxCore.scala` + `Stage3RingBuffer.scala`):** `stage4BusyReg = RegNext(stage4.io.busy || stage5.io.busy)` cuts the Stage 4/5 → Stage 3 `trigMem.CEB` path, while `downBusy = io.stage4Busy || stage4StartR || stage4StartD1` bridges the 1-cycle registration delay so Stage 3 never double-dispatches.

### 4.6 Technique 5: Elastic Rate Matching & FWFT Skid Buffering

In [`Stage6aFrameSerializer.scala`](../hw/spinal/core/Stage6aFrameSerializer.scala#L119-L163), `fifoMem` (`SdpBram`) has a **2-cycle read latency**, whereas AXI4-Stream (`m_axis_frame`) expects zero-bubble First-Word-Fall-Through (FWFT) semantics with arbitrary downstream `tready` stalls. Stage 6a solves this with a 4-entry `skidMem` and an in-flight credit counter:

```scala
val skidCount  = (skidWrPtr - skidRdPtr).resize(3 bits)
val inFlight   = rdPipe1.asUInt.resize(3 bits) + rdPipe2.asUInt.resize(3 bits)
val canIssueRd = !fifoEmpty && ((skidCount + inFlight) < U(skidDepth, 3 bits)) && !io.softReset
```

Because `rdPipe1` + `rdPipe2` track every read already inside `SdpBram`, `canIssueRd` guarantees `skidMem` can never overflow even if `m_axis_frame_tready` drops abruptly while 2 reads are in flight, and still sustains 100% throughput (`1 beat/cycle`) when `tready` is high.

---

## 5. Board Shell Front-End DDC & 3-Tier Verification (Brief)

### 5.1 bladeRF 1.0 x115 Shell & Zero-DSP 2× Half-Band DDC

Outside the vendor-agnostic `AdsbRxCore` (Stage 6b), [`adsb_bladerf_x115_shell.v`](../targets/bladerf_x115/rtl/adsb_bladerf_x115_shell.v) adapts the core to the Cyclone IV E (`EP4CE115`) and LMS6002D RFIC across four clock domains (`lms_rx_clk`, `aclk = 128 MHz`, `nios_clk = 80 MHz`, `fx3_pclk = 100 MHz`), supporting three runtime modes (`RAW_IQ_PASSTHROUGH`, `ADSB_RF_LIVE`, and `ADSB_SIGMF_REPLAY`) controlled through a stock `libbladeRF` GPIO CSR mailbox.

Because the LMS6002D lacks an internal digital decimation FIR, [`adsb_hb_ddc2x.v`](../targets/bladerf_x115/rtl/adsb_hb_ddc2x.v) runs in `lms_rx_clk` (`32 MHz` for `16 Msps`) using **0 DSPs**:
1. **Pre-mix gated 1-pole DC blocker** (`25-bit` `Q12.12` integrator, quiet gate `|I|+|Q| < 256`) so static ADC DC never aliases to the `±4 MHz` half-band Nyquist edge.
2. **Zero-DSP complex rotator** (`0`, `+fs/4 = [1, +j, -1, -j]`, or `-fs/4 = [1, -j, -1, +j]`) shifting `±4 MHz` LO offsets to baseband via pure sign/swap muxing.
3. **15-tap symmetric CSD half-band 2× decimator** (`h = [-11, 0, 52, 0, -162, 0, 633, 1024, 633, 0, -162, 0, 52, 0, -11] / 2048`, `>55 dB` stopband rejection, exact unit DC gain) followed by configurable `rf_lshift` (`0..4`, default `4` → `Q1.15`) and async-FIFO CDC into `AdsbRxCore`.

### 5.2 3-Tier Verification Pyramid vs. Python Golden Model

Every DSP equation and fixed-point rounding rule originates in the bit-accurate Python/NumPy golden model (`sim/golden_model/stage0..6a`, `fixed_point.py`, `export.py`) and is verified against the SpinalHDL RTL across three tiers:

| Tier | Toolchain & Location | What It Verifies |
| :--- | :--- | :--- |
| **Tier 1 (Unit)** | SpinalSim + ScalaTest + Verilator ([`hw/spinal/test/`](../hw/spinal/test/)) | Micro-unit bit-accuracy (`FixedPointOps`, `DspLeaves`, `RomGenerator`, Stages 0–3, exhaustive 6,328-syndrome + 100k-negative `Cuckoo2SlotCorrector`, and core smoke test). |
| **Tier 2 (Directed System)** | `cocotb 2.x` + Verilator ([`sim/tests/rtl/cocotb_adsb_tb.py`](../sim/tests/rtl/cocotb_adsb_tb.py)) | Full `AdsbRxCore` + AXI4-Lite CSR driven at `CLK_DIV=16` against `AdsbRxGoldenModel` under AWGN, CW spurs, Mode-A/C, DME interference, and board shell multi-clock tests (`sim/tests/bladerf_x115/`). |
| **Tier 3 (Full-Rate Soak)** | Non-tracing `-O3` C++ Verilator harness ([`sim/verilator_harness/adsb_verilator_sim.cpp`](../sim/verilator_harness/adsb_verilator_sim.cpp)) | High-speed Monte Carlo $E_b/N_0$ sensitivity sweeps, 1.0 s AWGN false-positive audits, and real 20 s Madrid 1090 MHz SigMF captures (with optional windowed FST tracing for debug). |
