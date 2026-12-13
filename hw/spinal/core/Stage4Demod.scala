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
    val ncoStepU28  = RegInit(U(0, 28 bits))
    val phaseAcc    = RegInit(U(0, 28 bits)) // Pre-biased by +32768 for 0-adder NCO ROM index
    val curRingAddr = RegInit(U(0, sampleAddrW bits))
    val sampleIdx   = RegInit(U(0, 11 bits)) // 0..1159
    val isPass2    = RegInit(False)

    // Pass 1 centered [128..1023] accumulator
    val zRe = RegInit(S(0, 28 bits))
    val zIm = RegInit(S(0, 28 bits))

    // CORDIC state (pipelined init + 2-cycle shift/add iteration for 128+ MHz)
    val cordicMagMax = RegInit(U(0, 28 bits))
    val cordicAbsRe  = RegInit(U(0, 28 bits))
    val cordicAbsIm  = RegInit(U(0, 28 bits))
    val cordicZReZ   = RegInit(False)
    val cordicZImZ   = RegInit(False)
    val cordicMsb    = RegInit(U(0, 5 bits))
    val cordicShDir  = RegInit(U(0, 2 bits)) // 0=eq, 1=rsh, 2=lsh
    val cordicShAmt  = RegInit(U(0, 4 bits))
    val xCoarseReg   = RegInit(S(0, 28 bits))
    val yCoarseReg   = RegInit(S(0, 28 bits))
    val xNormReg     = RegInit(S(0, 22 bits))
    val yNormReg     = RegInit(S(0, 22 bits))
    val cordicX      = RegInit(S(0, 22 bits))
    val cordicY      = RegInit(S(0, 22 bits))
    val cordicXShift = RegInit(S(0, 22 bits))
    val cordicYShift = RegInit(S(0, 22 bits))
    val cordicAtanR  = RegInit(U(0, 28 bits))
    val cordicAngle  = RegInit(U(0, 28 bits))
    val cordicIter   = RegInit(U(0, 4 bits))
    val thetaMid     = RegInit(U(0, 28 bits))

    // Pass 2 Manchester MF shift register (7 previous r samples) + pipelined running S_dc accumulator
    val rShift    = Vec(RegInit(S(0, 18 bits)), 7)
    val rDiffReg  = RegInit(S(0, 19 bits))
    val sDcAcc    = RegInit(S(0, 28 bits))
    val mfHalfIdx = RegInit(U(0, 11 bits))
    val mfHalfA   = RegInit(S(0, 21 bits))
    val mfHalfB   = RegInit(S(0, 21 bits))
    val mfSumIdx  = RegInit(U(0, 11 bits))
    val mfSumM    = RegInit(S(0, 21 bits))
    val mfSumSdc  = RegInit(S(0, 28 bits))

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
  val mfHalfValReg = RegInit(False)
  val mfSumValReg  = RegInit(False)
  val mfValidReg   = RegInit(False)

  jobStartReg  := False
  pass2DoneReg := False
  mfHalfValReg := False
  mfSumValReg  := False
  mfValidReg   := False

  // Pipeline tracking from Cycle 0 (ring/ROM read) to Cycle 9 (5-cycle mixer output): 9 cycles
  val pipeVal = RegInit(U(0, 9 bits))
  val pipeP2  = new ClockingArea(bootCd) {
    val p2  = Vec(RegInit(False), 9)
    val idx = Vec(RegInit(U(0, 11 bits)), 9)
  }

  val clearPipe = io.softReset || io.abort
  when(clearPipe) {
    pipeVal := 0
  } otherwise {
    pipeVal := (pipeVal(7 downto 0) ## readEnReg).asUInt
  }
  pipeP2.p2(0)  := boot.isPass2
  pipeP2.idx(0) := boot.sampleIdx
  for (i <- 1 until 9) {
    pipeP2.p2(i)  := pipeP2.p2(i - 1)
    pipeP2.idx(i) := pipeP2.idx(i - 1)
  }

  // =========================================================================
  // Cycle 0 -> 2: Ring Read & Quarter-Wave NCO ROM Lookup (aligned 2 cycles)
  // =========================================================================
  io.rdEn         := readEnReg
  io.rdSampleAddr := boot.curRingAddr

  val idx12  = boot.phaseAcc(27 downto 16)
  val ncoQ   = idx12(11 downto 10)
  val ncoR   = idx12(9 downto 0)
  val compR  = (U(1024, 11 bits) - ncoR.resize(11 bits))
  val compIsZero = (ncoR === 0) // compR == 1024 => cos(pi/2) == 0

  ncoRom.io.en_a   := readEnReg
  ncoRom.io.addr_a := ncoR
  ncoRom.io.en_b   := readEnReg
  ncoRom.io.addr_b := compR(9 downto 0)

  val romR       = RegNext(ncoRom.io.dout_a.asSInt)
  val romCompRaw = RegNext(ncoRom.io.dout_b.asSInt)

  val ncoPipe = new ClockingArea(bootCd) {
    val qD1   = RegNext(ncoQ, init = U(0, 2 bits))
    val qD2   = RegNext(qD1, init = U(0, 2 bits))
    val qD3   = RegNext(qD2, init = U(0, 2 bits))
    val czD1  = RegNext(compIsZero, init = False)
    val czD2  = RegNext(czD1, init = False)
  }
  val romComp = Mux(ncoPipe.czD2, S(0, 18 bits), romCompRaw)

  // Cycle 3: Pre-register +/- romR and +/- romComp (eliminates 18b neg carry before quadrant MUX!)
  val romRP   = RegNext(romR)
  val romRN   = RegNext(-romR)
  val romCP   = RegNext(romComp)
  val romCN   = RegNext(-romComp)
  val iqD3    = RegNext(io.rdIq)

  // Cycle 4: Pure 4:1 quadrant MUX aligned with delayed Ring IQ
  val iqD4    = RegNext(iqD3)
  val ncoMixB = Reg(ComplexSInt(18))
  switch(ncoPipe.qD3) {
    is(U(0, 2 bits)) { ncoMixB.re := romRP; ncoMixB.im := romCN }
    is(U(1, 2 bits)) { ncoMixB.re := romCN; ncoMixB.im := romRN }
    is(U(2, 2 bits)) { ncoMixB.re := romRN; ncoMixB.im := romCP }
    is(U(3, 2 bits)) { ncoMixB.re := romCP; ncoMixB.im := romRP }
  }

  // Cycles 5..9: Shared 5-cycle ComplexMul18
  mixer.io.a := iqD4
  mixer.io.b := ncoMixB

  val mixValid = pipeVal(8)
  val mixIsP2  = pipeP2.p2(8)
  val mixIdx   = pipeP2.idx(8)

  // Issue rDelayMem read 2 cycles ahead of mixValid (at pipe stage 6 -> ready at stage 8 = mixValid!)
  val rdDelValid = pipeVal(6) && pipeP2.p2(6) && (pipeP2.idx(6) >= U(896, 11 bits))
  val rdDelAddr  = (pipeP2.idx(6) - U(896, 11 bits))(9 downto 0)
  rDelayMem.io.rdEn   := rdDelValid
  rDelayMem.io.rdAddr := rdDelAddr
  rDelayMem.io.wrEn   := mixValid && mixIsP2
  rDelayMem.io.wrAddr := mixIdx(9 downto 0)
  rDelayMem.io.wrData := mixer.io.res.re

  // Pre-registered Pass 1 centered [128..1023] accumulate enable & Pass 2 rOut valid (cuts 11-bit compares!)
  val p1AccEn = RegNext(
    pipeVal(7) && !pipeP2.p2(7) && (pipeP2.idx(7) >= U(128, 11 bits)) && (pipeP2.idx(7) <= U(1023, 11 bits)),
    init = False,
  )
  val rOutValidR = RegNext(
    pipeVal(7) && pipeP2.p2(7) && (pipeP2.idx(7) >= U(896, 11 bits)),
    init = False,
  )
  when(p1AccEn && !clearPipe) {
    boot.zRe := boot.zRe + mixer.io.res.re.resize(28 bits)
    boot.zIm := boot.zIm + mixer.io.res.im.resize(28 bits)
  }

  when(mixValid && mixIsP2) {
    val rCur = mixer.io.res.re
    // Register (rCur - rOut) -> update running 896-sample carrier sum S_dc on next cycle
    val rOut = Mux(rOutValidR, rDelayMem.io.rdData, S(0, 18 bits))
    boot.rDiffReg := rCur.resize(19 bits) - rOut.resize(19 bits)

    // Shift 7-tap rShift
    boot.rShift(0) := rCur
    for (i <- 1 until 7) boot.rShift(i) := boot.rShift(i - 1)

    // Manchester matched filter valid for mixIdx >= 7 (3-cycle pipelined halves -> diff -> abs/sat)
    when(mixIdx >= U(7, 11 bits)) {
      mfHalfValReg   := True
      boot.mfHalfIdx := (mixIdx - U(7, 11 bits))
      boot.mfHalfA := boot.rShift(6).resize(21 bits) + boot.rShift(5).resize(21 bits) +
        boot.rShift(4).resize(21 bits) + boot.rShift(3).resize(21 bits)
      boot.mfHalfB := boot.rShift(2).resize(21 bits) + boot.rShift(1).resize(21 bits) +
        boot.rShift(0).resize(21 bits) + rCur.resize(21 bits)
    }
  }

  // Pipelined S_dc update & MF diff (runs 1 cycle after mixValid && mixIsP2, aligned with mfHalfValReg!)
  val sDcUpdEn = RegNext(mixValid && mixIsP2 && !clearPipe, init = False)
  val sDcNext  = boot.sDcAcc + boot.rDiffReg.resize(28 bits)
  when(sDcUpdEn && !clearPipe) {
    boot.sDcAcc := sDcNext
  }

  when(mfHalfValReg && !clearPipe) {
    mfSumValReg   := True
    boot.mfSumIdx := boot.mfHalfIdx
    boot.mfSumM   := boot.mfHalfA - boot.mfHalfB
    boot.mfSumSdc := sDcNext
  }

  when(mfSumValReg && !clearPipe) {
    val mAbs = boot.mfSumM.abs
    mfValidReg  := True
    boot.outIdx := boot.mfSumIdx
    boot.outM   := boot.mfSumM
    boot.outLlr := FixedPointOps.satUnsigned(mAbs(mAbs.getWidth - 1 downto 4), 16)
    boot.outSdc := boot.mfSumSdc
  }

  // =========================================================================
  // 2-Pass + Pipelined CORDIC Control FSM (one-hot for 128+ MHz on ECP5)
  // =========================================================================
  val fsm = new StateMachine {
    setEncoding(binaryOneHot)
    val sIdle         = new State with EntryPoint
    val sPass1Start   = new State
    val sPass1Feed    = new State
    val sPass1Drain   = new State
    val sCordicInit1a  = new State
    val sCordicInit1a2 = new State
    val sCordicInit1b  = new State
    val sCordicInit2a  = new State
    val sCordicInit2b1 = new State
    val sCordicInit2b2 = new State
    val sCordicInit3   = new State
    val sCordicShift  = new State
    val sCordicAdd    = new State
    val sPass2Start   = new State
    val sPass2Feed    = new State
    val sPass2Drain   = new State

    sIdle.whenIsActive {
      readEnReg := False
      when(io.start && !io.softReset && !io.abort) {
        boot.jobDisp := io.dispatch
        goto(sPass1Start)
      }
    }

    sPass1Start.whenIsActive {
      // nco_step_u28 = ((freq_q1_31 + 4) >>> 3) & ((1<<28)-1)
      val fExt   = boot.jobDisp.freqNormQ1_31.resize(33 bits)
      val fRound = fExt + S(4, 33 bits)
      boot.ncoStepU28  := fRound(30 downto 3).asUInt
      boot.phaseAcc    := U(32768, 28 bits) // Pre-biased by +0.5 LSB for direct NCO ROM indexing
      boot.curRingAddr := boot.jobDisp.startSampleCnt(sampleAddrW - 1 downto 0)
      boot.sampleIdx   := 0
      boot.isPass2     := False
      boot.zRe         := 0
      boot.zIm         := 0
      readEnReg        := True
      goto(sPass1Feed)
    }

    sPass1Feed.whenIsActive {
      boot.phaseAcc    := boot.phaseAcc + boot.ncoStepU28
      boot.curRingAddr := boot.curRingAddr + 1
      when(boot.sampleIdx === U(cfg.stage4Samples - 1, 11 bits)) {
        readEnReg := False
        goto(sPass1Drain)
      } otherwise {
        boot.sampleIdx := boot.sampleIdx + 1
      }
    }

    sPass1Drain.whenIsActive {
      when(mixValid && !mixIsP2 && (mixIdx === U(cfg.stage4Samples - 1, 11 bits))) {
        goto(sCordicInit1a)
      }
    }

    // Cycle 1a: Separate 28-bit abs & zero checks from max compare and cordicAngle.LSR (cuts 9.36 ns!)
    sCordicInit1a.whenIsActive {
      boot.cordicAbsRe := boot.zRe.abs
      boot.cordicAbsIm := boot.zIm.abs
      boot.cordicZReZ  := (boot.zRe === 0)
      boot.cordicZImZ  := (boot.zIm === 0)
      goto(sCordicInit1a2)
    }

    sCordicInit1a2.whenIsActive {
      when(boot.cordicZReZ && boot.cordicZImZ) {
        boot.cordicAngle := 0
        goto(sPass2Start)
      } otherwise {
        boot.cordicMagMax := Mux(boot.cordicAbsRe > boot.cordicAbsIm, boot.cordicAbsRe, boot.cordicAbsIm)
        goto(sCordicInit1b)
      }
    }

    // Cycle 1b: Tree-CLZ on registered magMax
    sCordicInit1b.whenIsActive {
      val lz = FixedPointOps.clzUInt(boot.cordicMagMax) // 0..28
      boot.cordicMsb := (U(27, 5 bits) - lz.resize(5 bits))
      goto(sCordicInit2a)
    }

    // Cycle 2a: Precompute shift direction & 4-bit shift amount (cuts 11.38 ns barrel-shift path!)
    sCordicInit2a.whenIsActive {
      val msb = boot.cordicMsb
      when(msb > U(14, 5 bits)) {
        boot.cordicShDir := U(1, 2 bits)
        boot.cordicShAmt := (msb - U(14, 5 bits))(3 downto 0)
      } elsewhen (msb < U(14, 5 bits)) {
        boot.cordicShDir := U(2, 2 bits)
        boot.cordicShAmt := (U(14, 5 bits) - msb)(3 downto 0)
      } otherwise {
        boot.cordicShDir := U(0, 2 bits)
        boot.cordicShAmt := U(0, 4 bits)
      }
      goto(sCordicInit2b1)
    }

    // Cycle 2b1..2b2: 2-stage coarse (4-bit) -> fine (1-bit) barrel-shift normalize (cuts 7.88 ns yNormReg!)
    sCordicInit2b1.whenIsActive {
      def coarseShift(v: SInt, dir: UInt, hi: UInt): SInt = {
        val r = SInt(28 bits)
        when(dir === U(1, 2 bits)) {
          r := hi.mux(
            U(0, 2 bits) -> v,
            U(1, 2 bits) -> v(27 downto 4).resize(28 bits),
            U(2, 2 bits) -> v(27 downto 8).resize(28 bits),
            default      -> v(27 downto 12).resize(28 bits),
          )
        } elsewhen (dir === U(2, 2 bits)) {
          r := hi.mux(
            U(0, 2 bits) -> v,
            U(1, 2 bits) -> (v |<< 4).resize(28 bits),
            U(2, 2 bits) -> (v |<< 8).resize(28 bits),
            default      -> (v |<< 12).resize(28 bits),
          )
        } otherwise {
          r := v
        }
        r
      }
      val hi = boot.cordicShAmt(3 downto 2)
      boot.xCoarseReg := coarseShift(boot.zRe, boot.cordicShDir, hi)
      boot.yCoarseReg := coarseShift(boot.zIm, boot.cordicShDir, hi)
      goto(sCordicInit2b2)
    }

    sCordicInit2b2.whenIsActive {
      def fineShift(v: SInt, dir: UInt, lo: UInt): SInt = {
        val r = SInt(22 bits)
        when(dir === U(1, 2 bits)) {
          r := lo.mux(
            U(0, 2 bits) -> v.resize(22 bits),
            U(1, 2 bits) -> v(27 downto 1).resize(22 bits),
            U(2, 2 bits) -> v(27 downto 2).resize(22 bits),
            default      -> v(27 downto 3).resize(22 bits),
          )
        } elsewhen (dir === U(2, 2 bits)) {
          r := lo.mux(
            U(0, 2 bits) -> v.resize(22 bits),
            U(1, 2 bits) -> (v.resize(22 bits) |<< 1),
            U(2, 2 bits) -> (v.resize(22 bits) |<< 2),
            default      -> (v.resize(22 bits) |<< 3),
          )
        } otherwise {
          r := v.resize(22 bits)
        }
        r
      }
      val lo = boot.cordicShAmt(1 downto 0)
      boot.xNormReg := fineShift(boot.xCoarseReg, boot.cordicShDir, lo)
      boot.yNormReg := fineShift(boot.yCoarseReg, boot.cordicShDir, lo)
      goto(sCordicInit3)
    }

    // Cycle 3: Pre-rotate into right half-plane (x >= 0)
    sCordicInit3.whenIsActive {
      val xNorm = boot.xNormReg
      val yNorm = boot.yNormReg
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
      goto(sCordicShift)
    }

    // 2-cycle pipelined CORDIC iteration: shift -> add/sub
    sCordicShift.whenIsActive {
      val i = boot.cordicIter
      boot.cordicXShift := (boot.cordicX >> i)
      boot.cordicYShift := (boot.cordicY >> i)
      boot.cordicAtanR  := cordicAtanVec(i)
      goto(sCordicAdd)
    }

    sCordicAdd.whenIsActive {
      val i         = boot.cordicIter
      val nextAngle = Mux(boot.cordicY >= 0, boot.cordicAngle + boot.cordicAtanR, boot.cordicAngle - boot.cordicAtanR)

      when(boot.cordicY >= 0) {
        boot.cordicX := boot.cordicX + boot.cordicYShift
        boot.cordicY := boot.cordicY - boot.cordicXShift
      } otherwise {
        boot.cordicX := boot.cordicX - boot.cordicYShift
        boot.cordicY := boot.cordicY + boot.cordicXShift
      }
      boot.cordicAngle := nextAngle

      when(i === U(15, 4 bits)) {
        goto(sPass2Start)
      } otherwise {
        boot.cordicIter := i + 1
        goto(sCordicShift)
      }
    }

    sPass2Start.whenIsActive {
      boot.thetaMid    := boot.cordicAngle
      boot.phaseAcc    := boot.cordicAngle + U(32768, 28 bits)
      boot.curRingAddr := boot.jobDisp.startSampleCnt(sampleAddrW - 1 downto 0)
      boot.sampleIdx   := 0
      boot.isPass2     := True
      boot.sDcAcc      := 0
      readEnReg        := True
      jobStartReg      := True
      goto(sPass2Feed)
    }

    sPass2Feed.whenIsActive {
      boot.phaseAcc    := boot.phaseAcc + boot.ncoStepU28
      boot.curRingAddr := boot.curRingAddr + 1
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
