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

  // Register incoming IQ sample locally so 32x DP16KD ringMem.wrEn is decoupled from Stage 0/1
  val iqValidD1 = RegNext(io.iqValid && !io.softReset, init = False)
  val sampleCnt = RegInit(U(0, 48 bits))
  val wrBoot = new ClockingArea(bootCd) {
    val iqBitsD1 = RegNext(io.iqData.re.asBits ## io.iqData.im.asBits, init = B(0, 32 bits))
    val evenHold = RegInit(B(0, 32 bits))
  }

  val curIqBits = wrBoot.iqBitsD1
  val isOddWr   = sampleCnt(0)

  when(io.softReset) {
    sampleCnt := 0
  } elsewhen (iqValidD1) {
    when(!isOddWr) {
      wrBoot.evenHold := curIqBits
    }
    sampleCnt := sampleCnt + 1
  }

  ringMem.io.wrEn   := iqValidD1 && isOddWr && !io.softReset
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

  // Register incoming trigger from Stage 2 & trigMem write port (cuts 9.10 ns trigMem.ADA* & fifoWrPtr.CE!)
  val trigInValR = RegNext(io.trigIn.valid && !io.softReset, init = False)
  val fifoFullR  = RegNext(fifoFull && !io.softReset, init = False)
  val trigInBoot = new ClockingArea(bootCd) {
    val startLow20 = RegNext(io.trigIn.payload.startSampleCnt(19 downto 0), init = U(0, 20 bits))
    val freqQ1_31  = RegNext(io.trigIn.payload.freqNormQ1_31, init = S(0, 32 bits))
    val log2Nf     = RegNext(io.trigIn.payload.log2NfQ8_8, init = S(0, 16 bits))
  }

  // Triggers arrive at most once per hop (2048 cycles), so 1-cycle registered fifoFullR is 100% exact!
  val pushOk   = trigInValR && !fifoFullR && !io.softReset
  val pushDrop = trigInValR && fifoFullR && !io.softReset

  // Direct registered write port -> DP16KD.ADA/DIA (0 LUTs, 0 CCUs before trigMem!)
  val trigWrEnR = RegInit(False)
  when(io.softReset) {
    trigWrEnR := False
  } otherwise {
    trigWrEnR := pushOk
  }
  val trigWrBoot = new ClockingArea(bootCd) {
    val wrAddr = RegNext(fifoWrPtr(fifoAddrW - 1 downto 0), init = U(0, fifoAddrW bits))
    val wrData = RegNext(
      trigInBoot.startLow20.asBits ## trigInBoot.freqQ1_31.asBits ## trigInBoot.log2Nf.asBits ## B(0, 4 bits),
      init = B(0, 72 bits),
    )
  }

  trigMem.io.wrEn   := trigWrEnR
  trigMem.io.wrAddr := trigWrBoot.wrAddr
  trigMem.io.wrData := trigWrBoot.wrData

  // =========================================================================
  // 3. Trigger Peek, Stale Guard & Live Overrun Monitor
  // =========================================================================
  // Small 4-state prefetch FSM to absorb 2-cycle SdpBram read + pipeline age/startSampleCnt calculation
  val peekState  = RegInit(U(0, 3 bits)) // 0=IDLE, 1=RD_WAIT1, 2=RD_WAIT2, 3=CALC, 4=DISPATCH
  val activeJob  = RegInit(False)
  val overrunHit = RegInit(False)

  val arbBoot = new ClockingArea(bootCd) {
    val activeStartCnt  = RegInit(U(0, 48 bits))
    val peekAge20       = RegInit(U(0, 20 bits))
    val peekIsStale     = RegInit(False)
    val peekIsReady     = RegInit(False)
    val peekSampleCnt48 = RegInit(U(0, 48 bits))
    val peekStart48     = RegInit(U(0, 48 bits))
    val peekFreqQ1_31   = RegInit(S(0, 32 bits))
    val peekLog2Nf      = RegInit(S(0, 16 bits))
    val dispReg        = Reg(Stage3Dispatch())
    dispReg.startSampleCnt init 0
    dispReg.freqNormQ1_31 init 0
    dispReg.log2NfQ8_8 init 0
  }

  val trigServedPl  = RegInit(False)
  val trigStalePl   = RegInit(False)
  val stage4StartR  = RegInit(False)
  val stage4StartD1 = RegNext(stage4StartR, init = False)
  val stage4AbortR  = RegInit(False)

  trigServedPl := False
  trigStalePl  := False
  stage4StartR := False
  stage4AbortR := False

  val downBusy      = io.stage4Busy || stage4StartR || stage4StartD1
  val trigRdEnR     = RegInit(False)
  val trigRdAddrR   = RegNext(fifoRdPtr(fifoAddrW - 1 downto 0), init = U(0, fifoAddrW bits))
  when(io.softReset) {
    trigRdEnR := False
  } otherwise {
    trigRdEnR := (peekState === U(0, 3 bits)) && !fifoEmpty && !downBusy
  }
  trigMem.io.rdEn   := trigRdEnR
  trigMem.io.rdAddr := trigRdAddrR

  val liveAgeReg = RegNext((sampleCnt(19 downto 0) - arbBoot.activeStartCnt(19 downto 0)).resize(20 bits), init = U(0, 20 bits))

  when(io.softReset) {
    fifoWrPtr  := 0
    fifoRdPtr  := 0
    peekState  := 0
    activeJob  := False
    overrunHit := False
  } otherwise {
    when(trigWrEnR) {
      fifoWrPtr := fifoWrPtr + 1
    }

    // Track active Stage 4 job for live Pass-2 ring-overrun check
    when(!downBusy) {
      activeJob  := False
      overrunHit := False
    }
    when(activeJob && io.stage4Busy && !overrunHit && !stage4StartR && !stage4StartD1) {
      when(liveAgeReg >= U(cfg.ringDepth, 20 bits)) {
        overrunHit   := True
        stage4AbortR := True
      }
    }

    switch(peekState) {
      is(U(0, 3 bits)) {
        when(!fifoEmpty && !downBusy) {
          peekState := U(1, 3 bits)
        }
      }
      is(U(1, 3 bits)) {
        peekState := U(2, 3 bits)
      }
      is(U(2, 3 bits)) {
        peekState := U(3, 3 bits)
      }
      is(U(3, 3 bits)) {
        peekState := U(4, 3 bits)
      }
      is(U(4, 3 bits)) {
        val rawWord    = trigMem.io.rdData
        val startLow20 = rawWord(71 downto 52).asUInt
        arbBoot.peekAge20       := (sampleCnt(19 downto 0) - startLow20).resize(20 bits)
        arbBoot.peekSampleCnt48 := sampleCnt
        arbBoot.peekFreqQ1_31   := rawWord(51 downto 20).asSInt
        arbBoot.peekLog2Nf      := rawWord(19 downto 4).asSInt
        peekState               := U(5, 3 bits)
      }
      is(U(5, 3 bits)) {
        val maxAge20    = U(cfg.ringDepth - cfg.ringStaleMargin, 20 bits)
        val neededAge20 = U(cfg.stage4Samples + 1, 20 bits)
        arbBoot.peekStart48 := arbBoot.peekSampleCnt48 - arbBoot.peekAge20.resize(48 bits)
        arbBoot.peekIsStale := (arbBoot.peekAge20 >= maxAge20)
        arbBoot.peekIsReady := (arbBoot.peekAge20 >= neededAge20)
        peekState           := U(6, 3 bits)
      }
      default {
        when(arbBoot.peekIsStale) {
          // Pre-pop stale guard: drop immediately
          fifoRdPtr   := fifoRdPtr + 1
          trigStalePl := True
          peekState   := U(0, 3 bits)
        } elsewhen (arbBoot.peekIsReady && !downBusy) {
          // Pop and dispatch to Stage 4
          fifoRdPtr                      := fifoRdPtr + 1
          arbBoot.activeStartCnt         := arbBoot.peekStart48
          arbBoot.dispReg.startSampleCnt := arbBoot.peekStart48
          arbBoot.dispReg.freqNormQ1_31  := arbBoot.peekFreqQ1_31
          arbBoot.dispReg.log2NfQ8_8     := arbBoot.peekLog2Nf
          activeJob                      := True
          overrunHit                     := False
          stage4StartR                   := True
          trigServedPl                   := True
          peekState                      := U(0, 3 bits)
        } otherwise {
          // Re-check age on next cycle as sampleCnt advances
          peekState := U(4, 3 bits)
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
