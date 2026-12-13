package adsb.core

import adsb.dsp.{ComplexSInt, SdpBram}
import spinal.core._
import spinal.lib._

/** Trigger job dispatched from Stage 3 to Stage 4. */
case class Stage3Dispatch() extends Bundle {
  val startSampleCnt = UInt(48 bits)
  val freqNormQ1_31  = SInt(32 bits)
  val log2NfQ8_8     = SInt(16 bits)
}

/** Stage 3: Elastic 16-bit I/Q Ring Buffer (packed 8k x 64-bit) & Safe 64x72 Trigger FIFO.
  *
  * Matches doc/fpga_architecture.md §2 & sim/golden_model/stage3_ring_buffer.py:
  * - Packs 2 consecutive 32-bit IQ samples per 64-bit SDP BRAM word (16 BRAM36 / 52 M10K / 32 EBR18).
  * - Free-running 48-bit `sampleCnt` incremented strictly on `inIq.fire`.
  * - Non-blocking 64 x 72-bit SDP Trigger FIFO (never backpressures Stages 1-2; drops on full).
  * - Pre-pop stale guard: 1-cycle drop if `(sampleCnt - startSampleCnt) >= (ringDepth - staleMargin)`.
  * - Live Pass-2 overrun monitor: flags `ringOverrunPulse` & asserts `stage4Abort` if buffer wraps.
  * - Zero async resets; working datapath registers use BOOT initial values.
  */
class Stage3RingBuffer(val cfg: AdsbRxConfig) extends Component {
  val sampleAddrW = log2Up(cfg.ringDepth)      // 14 for 16k, 13 for 8k
  val wordAddrW   = log2Up(cfg.ringDepth / 2)  // 13 for 16k, 12 for 8k
  val fifoAddrW   = log2Up(cfg.trigFifoDepth)  // 6 for 64

  val io = new Bundle {
    val softReset = in Bool ()
    // Post-Stage-0 IQ stream (tap/snoop: always ready, never stalls Stage 0/1)
    val iqValid   = in Bool ()
    val iqData    = in(ComplexSInt(16))

    // Non-blocking trigger ingress from Stage 2
    val trigIn    = slave Flow (Stage2Trigger())

    // Dispatch & Ring Buffer read port to Stage 4
    val stage4Busy     = in Bool ()
    val stage4Start    = out Bool ()
    val stage4Dispatch = out(Stage3Dispatch())
    val stage4Abort    = out Bool ()
    val rdEn           = in Bool ()
    val rdSampleAddr   = in UInt (sampleAddrW bits)
    val rdIq           = out(ComplexSInt(16))

    // Status strobes & sample counter to CSR
    val sampleCnt          = out UInt (48 bits)
    val trigRxPulse        = out Bool ()
    val trigServedPulse    = out Bool ()
    val trigFifoDropPulse  = out Bool ()
    val trigStaleDropPulse = out Bool ()
    val ringOverrunPulse   = out Bool ()
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // =========================================================================
  // 1. Packed 2-Sample/Word 64-bit Ring Buffer (8k x 64 for 16k; 4k x 64 for 8k)
  // =========================================================================
  val ringMem = new SdpBram(Bits(64 bits), cfg.ringDepth / 2)

  val sampleCnt = RegInit(U(0, 48 bits))
  val wrBoot = new ClockingArea(bootCd) {
    val evenHold = RegInit(B(0, 32 bits))
  }

  val curIqBits = io.iqData.re.asBits ## io.iqData.im.asBits
  val isOddWr   = sampleCnt(0)

  when(io.softReset) {
    sampleCnt := 0
  } elsewhen (io.iqValid) {
    when(!isOddWr) {
      wrBoot.evenHold := curIqBits
    }
    sampleCnt := sampleCnt + 1
  }

  ringMem.io.wrEn   := io.iqValid && isOddWr && !io.softReset
  ringMem.io.wrAddr := sampleCnt(sampleAddrW - 1 downto 1)
  ringMem.io.wrData := curIqBits ## wrBoot.evenHold // [63:32]=odd sample, [31:0]=even sample

  // Stage 4 read port (2-cycle SdpBram latency; delay LSB 2 cycles to pick even/odd half)
  ringMem.io.rdEn   := io.rdEn
  ringMem.io.rdAddr := io.rdSampleAddr(sampleAddrW - 1 downto 1)
  val rdOddD2 = new ClockingArea(bootCd) {
    val d1 = RegNext(io.rdSampleAddr(0), init = False)
    val d2 = RegNext(d1, init = False)
  }.d2

  val selected32 = Mux(rdOddD2, ringMem.io.rdData(63 downto 32), ringMem.io.rdData(31 downto 0))
  io.rdIq.re := selected32(31 downto 16).asSInt
  io.rdIq.im := selected32(15 downto 0).asSInt

  // =========================================================================
  // 2. Non-Blocking 64 x 72-bit Trigger FIFO (1 BRAM36 / 2 EBR18)
  // =========================================================================
  // Packed 72-bit word: [71:52]=startLow20, [51:20]=freqNormQ1_31, [19:4]=log2NfQ8_8, [3:0]=0
  val trigMem = new SdpBram(Bits(72 bits), cfg.trigFifoDepth)

  val fifoWrPtr = RegInit(U(0, fifoAddrW + 1 bits))
  val fifoRdPtr = RegInit(U(0, fifoAddrW + 1 bits))
  val fifoCount = (fifoWrPtr - fifoRdPtr).resize(fifoAddrW + 1 bits)
  val fifoFull  = fifoCount === U(cfg.trigFifoDepth, fifoAddrW + 1 bits)
  val fifoEmpty = fifoWrPtr === fifoRdPtr

  val pushOk   = io.trigIn.valid && !fifoFull && !io.softReset
  val pushDrop = io.trigIn.valid && fifoFull && !io.softReset

  trigMem.io.wrEn   := pushOk
  trigMem.io.wrAddr := fifoWrPtr(fifoAddrW - 1 downto 0)
  trigMem.io.wrData := io.trigIn.payload.startSampleCnt(19 downto 0).asBits ##
    io.trigIn.payload.freqNormQ1_31.asBits ##
    io.trigIn.payload.log2NfQ8_8.asBits ##
    B(0, 4 bits)

  // =========================================================================
  // 3. Trigger Peek, Stale Guard & Live Overrun Monitor
  // =========================================================================
  // Small 3-state prefetch FSM to absorb 2-cycle SdpBram read latency cleanly
  val peekState  = RegInit(U(0, 2 bits)) // 0=IDLE, 1=RD_WAIT1, 2=RD_WAIT2, 3=READY
  val activeJob  = RegInit(False)
  val overrunHit = RegInit(False)

  val arbBoot = new ClockingArea(bootCd) {
    val activeStartCnt = RegInit(U(0, 48 bits))
    val dispReg        = Reg(Stage3Dispatch())
    dispReg.startSampleCnt init 0
    dispReg.freqNormQ1_31 init 0
    dispReg.log2NfQ8_8 init 0
  }

  val trigServedPl = RegInit(False)
  val trigStalePl  = RegInit(False)
  val stage4StartR = RegInit(False)
  val stage4AbortR = RegInit(False)

  trigServedPl := False
  trigStalePl  := False
  stage4StartR := False
  stage4AbortR := False

  trigMem.io.rdEn   := (peekState === U(0, 2 bits)) && !fifoEmpty && !io.stage4Busy && !stage4StartR
  trigMem.io.rdAddr := fifoRdPtr(fifoAddrW - 1 downto 0)

  when(io.softReset) {
    fifoWrPtr  := 0
    fifoRdPtr  := 0
    peekState  := 0
    activeJob  := False
    overrunHit := False
  } otherwise {
    when(pushOk) {
      fifoWrPtr := fifoWrPtr + 1
    }

    // Track active Stage 4 job for live Pass-2 ring-overrun check
    when(!io.stage4Busy && !stage4StartR) {
      activeJob  := False
      overrunHit := False
    }
    when(activeJob && io.stage4Busy && !overrunHit) {
      val liveAge = sampleCnt - arbBoot.activeStartCnt
      when(liveAge >= U(cfg.ringDepth, 48 bits)) {
        overrunHit   := True
        stage4AbortR := True
      }
    }

    switch(peekState) {
      is(U(0, 2 bits)) {
        when(!fifoEmpty && !io.stage4Busy && !stage4StartR) {
          peekState := U(1, 2 bits)
        }
      }
      is(U(1, 2 bits)) {
        peekState := U(2, 2 bits)
      }
      is(U(2, 2 bits)) {
        peekState := U(3, 2 bits)
      }
      is(U(3, 2 bits)) {
        val rawWord     = trigMem.io.rdData
        val startLow20  = rawWord(71 downto 52).asUInt
        val freqQ1_31   = rawWord(51 downto 20).asSInt
        val log2NfQ8_8  = rawWord(19 downto 4).asSInt
        val age20       = (sampleCnt(19 downto 0) - startLow20).resize(20 bits)
        val startFull48 = sampleCnt - age20.resize(48 bits)
        val maxAge      = U(cfg.ringDepth - cfg.ringStaleMargin, 48 bits)
        val neededEnd   = startFull48 + U(cfg.stage4Samples + 1, 48 bits) // +1 ensures final odd sample flushed to 64b BRAM

        when(age20.resize(48 bits) >= maxAge) {
          // Pre-pop stale guard: drop immediately in 1 cycle
          fifoRdPtr   := fifoRdPtr + 1
          trigStalePl := True
          peekState   := U(0, 2 bits)
        } elsewhen (sampleCnt >= neededEnd && !io.stage4Busy) {
          // Pop and dispatch to Stage 4
          fifoRdPtr                      := fifoRdPtr + 1
          arbBoot.activeStartCnt         := startFull48
          arbBoot.dispReg.startSampleCnt := startFull48
          arbBoot.dispReg.freqNormQ1_31  := freqQ1_31
          arbBoot.dispReg.log2NfQ8_8     := log2NfQ8_8
          activeJob                      := True
          overrunHit                     := False
          stage4StartR                   := True
          trigServedPl                   := True
          peekState                      := U(0, 2 bits)
        }
      }
    }
  }

  io.sampleCnt          := sampleCnt
  io.stage4Start        := stage4StartR
  io.stage4Dispatch     := arbBoot.dispReg
  io.stage4Abort        := stage4AbortR
  io.trigRxPulse        := io.trigIn.valid && !io.softReset
  io.trigServedPulse    := trigServedPl
  io.trigFifoDropPulse  := pushDrop
  io.trigStaleDropPulse := trigStalePl
  io.ringOverrunPulse   := stage4AbortR
}
