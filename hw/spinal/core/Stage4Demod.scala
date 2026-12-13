package adsb.core

import adsb.dsp._
import spinal.core._
import spinal.lib.fsm._

/** Stage 4: 2-Pass Coherent NCO Mixer, Centered-896 CORDIC Phase Sync & Manchester MF.
  *
  * Exact hardware implementation of sim/golden_model/stage4_demod.py:
  * - Reads 1,160 samples twice from Stage 3 Ring Buffer (Pass 1 & Pass 2).
  * - Shared 28-bit DDS/NCO with 1024x18 quarter-wave TDP ROM (0.5 BRAM36 / 1 EBR18)
  *   + shared ComplexMul18 (4 DSPs).
  * - Pass 1 accumulates centered [128..1023] in Q12.16 (28-bit signed).
  * - 16-iter 0-DSP CLZ-normalized CORDIC atan2 extracts midpoint carrier phase theta_mid.
  * - Pass 2 seeds NCO with phi_0 = theta_mid, feeds coherent real r[n] into:
  *     * 0-DSP Manchester Matched Filter m[n] (21-bit signed, n = 0..1152)
  *     * 0-DSP running 896-sample carrier sum S_dc(tau) via 1024x18 SDP delay BRAM.
  * - Zero async resets; datapath & working regs use BOOT initial values.
  */
class Stage4Demod(val cfg: AdsbRxConfig) extends Component {
  val sampleAddrW = log2Up(cfg.ringDepth)

  val io = new Bundle {
    val softReset  = in Bool ()
    val abort      = in Bool ()
    val start      = in Bool ()
    val dispatch   = in(Stage3Dispatch())
    val busy       = out Bool ()

    // Stage 3 Ring Buffer read port (2-cycle read latency)
    val rdEn         = out Bool ()
    val rdSampleAddr = out UInt (sampleAddrW bits)
    val rdIq         = in(ComplexSInt(16))

    // Streaming Pass-2 output to Stage 5
    val jobStart     = out Bool ()
    val jobAbort     = out Bool ()
    val jobDispatch  = out(Stage3Dispatch())
    val mfValid      = out Bool ()
    val mfIdx        = out UInt (11 bits) // 0..1152
    val mfM          = out SInt (21 bits)
    val mfLlr        = out UInt (16 bits)
    val mfSdc        = out SInt (28 bits) // sum(r[mIdx-888 .. mIdx+7]) = S_dc(tau)
    val pass2Done    = out Bool ()
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // Quarter-wave NCO ROM (1024 x 18-bit TDP BlackBox; r == 1024 muxed to 0)
  val ncoRom = new RomTdpHexBlackBox(
    addrWidth = 10,
    dataWidth = 18,
    initFile = cfg.romPath("nco_qwave.hex"),
    depth = 1024,
  )

  // Shared 4-mult <=18x18 complex mixer (4-cycle latency)
  val mixer = new ComplexMul18(16, 18, shift = 16, outBits = 18)

  // 896-sample delay BRAM for exact running S_dc(tau) during Pass 2 (0.5 BRAM36 / 1 EBR18)
  val rDelayMem = new SdpBram(SInt(18 bits), 1024)

  val cordicAtanVec = Vec(RomGenerator.cordicAtanU28.map(v => U(v, 28 bits)))

  val boot = new ClockingArea(bootCd) {
    val jobDisp    = Reg(Stage3Dispatch())
    jobDisp.startSampleCnt init 0; jobDisp.freqNormQ1_31 init 0; jobDisp.log2NfQ8_8 init 0
    val ncoStepU28 = RegInit(U(0, 28 bits))
    val phaseAcc   = RegInit(U(0, 28 bits))
    val sampleIdx  = RegInit(U(0, 11 bits)) // 0..1159
    val isPass2    = RegInit(False)

    // Pass 1 centered [128..1023] accumulator
    val zRe = RegInit(S(0, 28 bits))
    val zIm = RegInit(S(0, 28 bits))

    // CORDIC state
    val cordicX     = RegInit(S(0, 22 bits))
    val cordicY     = RegInit(S(0, 22 bits))
    val cordicAngle = RegInit(U(0, 28 bits))
    val cordicIter  = RegInit(U(0, 4 bits))
    val thetaMid    = RegInit(U(0, 28 bits))

    // Pass 2 Manchester MF shift register (7 previous r samples) + running S_dc accumulator
    val rShift = Vec(RegInit(S(0, 18 bits)), 7)
    val sDcAcc = RegInit(S(0, 28 bits))

    // Output registers to Stage 5
    val outIdx = RegInit(U(0, 11 bits))
    val outM   = RegInit(S(0, 21 bits))
    val outLlr = RegInit(U(0, 16 bits))
    val outSdc = RegInit(S(0, 28 bits))
  }

  // Minimal sync control strobes
  val readEnReg    = RegInit(False)
  val jobStartReg  = RegInit(False)
  val pass2DoneReg = RegInit(False)
  val mfValidReg   = RegInit(False)

  jobStartReg  := False
  pass2DoneReg := False
  mfValidReg   := False

  // Pipeline tracking from Cycle 0 (ring/ROM read) to Cycle 7 (mixer output): 7 cycles
  val pipeVal = RegInit(U(0, 7 bits))
  val pipeP2  = new ClockingArea(bootCd) {
    val p2  = Vec(RegInit(False), 7)
    val idx = Vec(RegInit(U(0, 11 bits)), 7)
  }

  val clearPipe = io.softReset || io.abort
  when(clearPipe) {
    pipeVal := 0
  } otherwise {
    pipeVal := (pipeVal(5 downto 0) ## readEnReg).asUInt
  }
  pipeP2.p2(0)  := boot.isPass2
  pipeP2.idx(0) := boot.sampleIdx
  for (i <- 1 until 7) {
    pipeP2.p2(i)  := pipeP2.p2(i - 1)
    pipeP2.idx(i) := pipeP2.idx(i - 1)
  }

  // =========================================================================
  // Cycle 0 -> 2: Ring Read & Quarter-Wave NCO ROM Lookup (aligned 2 cycles)
  // =========================================================================
  io.rdEn         := readEnReg
  io.rdSampleAddr := (boot.jobDisp.startSampleCnt(sampleAddrW - 1 downto 0) + boot.sampleIdx.resize(sampleAddrW bits))

  val idx12  = ((boot.phaseAcc + U(32768, 28 bits)) >> 16)(11 downto 0)
  val ncoQ   = idx12(11 downto 10)
  val ncoR   = idx12(9 downto 0)
  val compR  = (U(1024, 11 bits) - ncoR.resize(11 bits))
  val compIsZero = (ncoR === 0) // compR == 1024 => cos(pi/2) == 0

  ncoRom.io.en_a   := readEnReg
  ncoRom.io.addr_a := ncoR
  ncoRom.io.en_b   := readEnReg
  ncoRom.io.addr_b := compR(9 downto 0)

  val romR    = RegNext(ncoRom.io.dout_a.asSInt)
  val romCompRaw = RegNext(ncoRom.io.dout_b.asSInt)

  val ncoPipe = new ClockingArea(bootCd) {
    val qD1   = RegNext(ncoQ, init = U(0, 2 bits))
    val qD2   = RegNext(qD1, init = U(0, 2 bits))
    val czD1  = RegNext(compIsZero, init = False)
    val czD2  = RegNext(czD1, init = False)
  }
  val romComp = Mux(ncoPipe.czD2, S(0, 18 bits), romCompRaw)

  // Cycle 3: Quadrant sign-flip aligned with delayed Ring IQ
  val iqD3    = RegNext(io.rdIq)
  val ncoMixB = Reg(ComplexSInt(18))
  switch(ncoPipe.qD2) {
    is(U(0, 2 bits)) { ncoMixB.re := romR; ncoMixB.im := -romComp }
    is(U(1, 2 bits)) { ncoMixB.re := -romComp; ncoMixB.im := -romR }
    is(U(2, 2 bits)) { ncoMixB.re := -romR; ncoMixB.im := romComp }
    is(U(3, 2 bits)) { ncoMixB.re := romComp; ncoMixB.im := romR }
  }

  // Cycles 4..7: Shared ComplexMul18
  mixer.io.a := iqD3
  mixer.io.b := ncoMixB

  val mixValid = pipeVal(6)
  val mixIsP2  = pipeP2.p2(6)
  val mixIdx   = pipeP2.idx(6)

  // Issue rDelayMem read 2 cycles ahead of mixValid (at pipe stage 4 -> ready at stage 6 = mixValid!)
  val rdDelValid = pipeVal(4) && pipeP2.p2(4) && (pipeP2.idx(4) >= U(896, 11 bits))
  val rdDelAddr  = (pipeP2.idx(4) - U(896, 11 bits))(9 downto 0)
  rDelayMem.io.rdEn   := rdDelValid
  rDelayMem.io.rdAddr := rdDelAddr
  rDelayMem.io.wrEn   := mixValid && mixIsP2
  rDelayMem.io.wrAddr := mixIdx(9 downto 0)
  rDelayMem.io.wrData := mixer.io.res.re

  // Pass 1 centered [128..1023] accumulation & Pass 2 Manchester MF + S_dc
  when(mixValid && !mixIsP2) {
    when(mixIdx >= U(128, 11 bits) && mixIdx <= U(1023, 11 bits)) {
      boot.zRe := boot.zRe + mixer.io.res.re.resize(28 bits)
      boot.zIm := boot.zIm + mixer.io.res.im.resize(28 bits)
    }
  }

  when(mixValid && mixIsP2) {
    val rCur = mixer.io.res.re
    // Update running 896-sample carrier sum S_dc
    val rOut   = Mux(mixIdx >= U(896, 11 bits), rDelayMem.io.rdData, S(0, 18 bits))
    val sDcNxt = boot.sDcAcc + rCur.resize(28 bits) - rOut.resize(28 bits)
    boot.sDcAcc := sDcNxt

    // Shift 7-tap rShift
    boot.rShift(0) := rCur
    for (i <- 1 until 7) boot.rShift(i) := boot.rShift(i - 1)

    // Manchester matched filter valid for mixIdx >= 7 (mIdx = mixIdx - 7 in 0..1152)
    when(mixIdx >= U(7, 11 bits)) {
      val firstHalf = boot.rShift(6).resize(21 bits) + boot.rShift(5).resize(21 bits) +
        boot.rShift(4).resize(21 bits) + boot.rShift(3).resize(21 bits)
      val secondHalf = boot.rShift(2).resize(21 bits) + boot.rShift(1).resize(21 bits) +
        boot.rShift(0).resize(21 bits) + rCur.resize(21 bits)
      val mVal = firstHalf - secondHalf
      val llr  = FixedPointOps.satUnsigned((mVal.abs >> 4), 16)

      mfValidReg  := True
      boot.outIdx := (mixIdx - U(7, 11 bits))
      boot.outM   := mVal
      boot.outLlr := llr
      boot.outSdc := sDcNxt
    }
  }

  // =========================================================================
  // 2-Pass + CORDIC Control FSM (minimal sync reset)
  // =========================================================================
  val fsm = new StateMachine {
    val sIdle       = new State with EntryPoint
    val sPass1Feed  = new State
    val sPass1Drain = new State
    val sCordicInit = new State
    val sCordicIter = new State
    val sPass2Feed  = new State
    val sPass2Drain = new State

    sIdle.whenIsActive {
      readEnReg := False
      when(io.start && !io.softReset && !io.abort) {
        boot.jobDisp    := io.dispatch
        // nco_step_u28 = ((freq_q1_31 + 4) >>> 3) & ((1<<28)-1)
        val fExt = io.dispatch.freqNormQ1_31.resize(33 bits)
        boot.ncoStepU28 := ((fExt + S(4, 33 bits)) >> 3).asUInt(27 downto 0)
        boot.phaseAcc   := 0
        boot.sampleIdx  := 0
        boot.isPass2    := False
        boot.zRe        := 0
        boot.zIm        := 0
        readEnReg       := True
        goto(sPass1Feed)
      }
    }

    sPass1Feed.whenIsActive {
      boot.phaseAcc := boot.phaseAcc + boot.ncoStepU28
      when(boot.sampleIdx === U(cfg.stage4Samples - 1, 11 bits)) {
        readEnReg := False
        goto(sPass1Drain)
      } otherwise {
        boot.sampleIdx := boot.sampleIdx + 1
      }
    }

    sPass1Drain.whenIsActive {
      when(mixValid && !mixIsP2 && (mixIdx === U(cfg.stage4Samples - 1, 11 bits))) {
        goto(sCordicInit)
      }
    }

    sCordicInit.whenIsActive {
      when(boot.zRe === 0 && boot.zIm === 0) {
        boot.thetaMid  := 0
        boot.phaseAcc  := 0
        boot.sampleIdx := 0
        boot.isPass2   := True
        boot.sDcAcc    := 0
        readEnReg      := True
        jobStartReg    := True
        goto(sPass2Feed)
      } otherwise {
        val absRe  = boot.zRe.abs // UInt(28 bits)
        val absIm  = boot.zIm.abs
        val magMax = Mux(absRe > absIm, absRe, absIm)
        val lz     = FixedPointOps.clzUInt(magMax) // 0..28
        val msb    = (U(27, 5 bits) - lz.resize(5 bits))

        val xNorm = SInt(22 bits)
        val yNorm = SInt(22 bits)
        when(msb > U(14, 5 bits)) {
          val sh = (msb - U(14, 5 bits))(3 downto 0)
          xNorm := (boot.zRe >> sh).resize(22 bits)
          yNorm := (boot.zIm >> sh).resize(22 bits)
        } elsewhen (msb < U(14, 5 bits)) {
          val sh = (U(14, 5 bits) - msb)(3 downto 0)
          xNorm := (boot.zRe.resize(22 bits) |<< sh)
          yNorm := (boot.zIm.resize(22 bits) |<< sh)
        } otherwise {
          xNorm := boot.zRe.resize(22 bits)
          yNorm := boot.zIm.resize(22 bits)
        }

        // Pre-rotate into right half-plane (x >= 0)
        when(xNorm < 0) {
          when(yNorm >= 0) {
            boot.cordicX     := yNorm
            boot.cordicY     := -xNorm
            boot.cordicAngle := U(1 << 26, 28 bits) // +pi/2
          } otherwise {
            boot.cordicX     := -yNorm
            boot.cordicY     := xNorm
            boot.cordicAngle := U(3 << 26, 28 bits) // -pi/2 mod 2^28
          }
        } otherwise {
          boot.cordicX     := xNorm
          boot.cordicY     := yNorm
          boot.cordicAngle := U(0, 28 bits)
        }
        boot.cordicIter := 0
        goto(sCordicIter)
      }
    }

    sCordicIter.whenIsActive {
      val i      = boot.cordicIter
      val xShift = (boot.cordicX >> i)
      val yShift = (boot.cordicY >> i)
      val atanV  = cordicAtanVec(i)
      val nextAngle = Mux(boot.cordicY >= 0, boot.cordicAngle + atanV, boot.cordicAngle - atanV)

      when(boot.cordicY >= 0) {
        boot.cordicX := boot.cordicX + yShift
        boot.cordicY := boot.cordicY - xShift
      } otherwise {
        boot.cordicX := boot.cordicX - yShift
        boot.cordicY := boot.cordicY + xShift
      }
      boot.cordicAngle := nextAngle

      when(i === U(15, 4 bits)) {
        boot.thetaMid  := nextAngle
        boot.phaseAcc  := nextAngle
        boot.sampleIdx := 0
        boot.isPass2   := True
        boot.sDcAcc    := 0
        readEnReg      := True
        jobStartReg    := True
        goto(sPass2Feed)
      } otherwise {
        boot.cordicIter := i + 1
      }
    }

    sPass2Feed.whenIsActive {
      boot.phaseAcc := boot.phaseAcc + boot.ncoStepU28
      when(boot.sampleIdx === U(cfg.stage4Samples - 1, 11 bits)) {
        readEnReg := False
        goto(sPass2Drain)
      } otherwise {
        boot.sampleIdx := boot.sampleIdx + 1
      }
    }

    sPass2Drain.whenIsActive {
      when(mfValidReg && (boot.outIdx === U(cfg.stage4Samples - 8, 11 bits))) {
        pass2DoneReg := True
        goto(sIdle)
      }
    }

    always {
      when(io.softReset || io.abort) {
        readEnReg := False
        goto(sIdle)
      }
    }
  }

  io.busy        := !fsm.isActive(fsm.sIdle)
  io.jobStart    := jobStartReg
  io.jobAbort    := io.abort
  io.jobDispatch := boot.jobDisp
  io.mfValid     := mfValidReg
  io.mfIdx       := boot.outIdx
  io.mfM         := boot.outM
  io.mfLlr       := boot.outLlr
  io.mfSdc       := boot.outSdc
  io.pass2Done   := pass2DoneReg
}
