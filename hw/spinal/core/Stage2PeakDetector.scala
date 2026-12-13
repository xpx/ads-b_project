package adsb.core

import adsb.dsp._
import spinal.core._
import spinal.lib._
import spinal.lib.fsm._

/** Trigger payload passed from Stage 2 into Stage 3's 64x72 Trigger FIFO. */
case class Stage2Trigger() extends Bundle {
  val startSampleCnt = UInt(48 bits)
  val freqNormQ1_31  = SInt(32 bits)
  val log2NfQ8_8     = SInt(16 bits)
  val peakPowerU36   = UInt(36 bits)
  val noiseFloorU36  = UInt(36 bits)
}

/** Stage 2: Masked 1D Peak Detector, Per-Bin CW Spur Blanker, CLZ OS-CFAR & Parabolic Freq.
  *
  * Exact streaming implementation of sim/golden_model/stage2_detector.py:
  * - 2x DspMul18 for exact 36-bit Mag^2 = I^2 + Q^2 (0 Mag^2 spectrum BRAM).
  * - 1x SdpBram(18, 2048) for per-bin E6M12 persistent CW spur blanker.
  * - Streaming 3-bin shift pipeline with circular wraparound for bins 0 and 1791.
  * - 74-bin CLZ+top-bit OS-CFAR histogram + burst-gated fractional leaky tracker.
  * - 0-DSP iterative dividers + 33-entry parabolic bias LUT + exact /7 frequency scaling.
  * - Zero async resets; working datapaths live in BOOT domain.
  */
class Stage2PeakDetector(val cfg: AdsbRxConfig) extends Component {
  val io = new Bundle {
    val csr           = in(AdsbCsrConfig())
    val inValid       = in Bool ()
    val inBinK        = in UInt (11 bits)
    val inWinStart    = in UInt (48 bits)
    val inMagRe       = in SInt (18 bits)
    val inMagIm       = in SInt (18 bits)
    val trigOut       = master Flow (Stage2Trigger())
    val noiseFloorU36 = out UInt (36 bits)
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // =========================================================================
  // 1. Streaming Mag^2 (2x DspMul18) aligned with CW Spur BRAM Read (2 cyc)
  // =========================================================================
  val mulRe = new DspMul18(18, 18)
  val mulIm = new DspMul18(18, 18)
  mulRe.io.a := io.inMagRe; mulRe.io.b := io.inMagRe
  mulIm.io.a := io.inMagIm; mulIm.io.b := io.inMagIm

  val spurMem = new SdpBram(UInt(18 bits), 2048)
  spurMem.io.rdEn   := io.inValid
  spurMem.io.rdAddr := io.inBinK

  // Minimal sync valid pipeline (3 cycles to Stage 2 compute)
  val vD1 = RegInit(False)
  val vD2 = RegInit(False)
  val vD3 = RegInit(False)
  when(io.csr.softReset) {
    vD1 := False; vD2 := False; vD3 := False
  } otherwise {
    vD1 := io.inValid; vD2 := vD1; vD3 := vD2
  }

  val pipeBoot = new ClockingArea(bootCd) {
    val kD1  = RegNext(io.inBinK, init = U(0, 11 bits))
    val kD2  = RegNext(kD1, init = U(0, 11 bits))
    val kD3  = RegNext(kD2, init = U(0, 11 bits))
    val wsD1 = RegNext(io.inWinStart, init = U(0, 48 bits))
    val wsD2 = RegNext(wsD1, init = U(0, 48 bits))
    val wsD3 = RegNext(wsD2, init = U(0, 48 bits))
  }

  // Acquisition state (minimal sync reset + softReset)
  val hopCount      = RegInit(U(0, 32 bits))
  val quietHops     = RegInit(U(0, 16 bits))
  val noiseFloorReg = RegInit(U(0, 36 bits))
  val noiseFloorAcc = RegInit(U(0, 48 bits)) // Q36.<shift>, shift <= 12
  val histCount     = RegInit(U(0, 2 bits))  // 0..3 hops accumulated in 3-hop history

  // Latched 0-DSP threshold products updated once per hop
  val threshBoot = new ClockingArea(bootCd) {
    val spurThreshX256 = RegInit(U(0, 52 bits))
    val preThreshU36   = RegInit(U(0, 36 bits))
    val detThreshU36   = RegInit(U(0, 36 bits))
    val seedCodeE6m12  = RegInit(U(0, 18 bits))
  }

  // Cycle 2 -> 3: Register exact 36-bit Mag^2 and unpacked CW spur background
  val mag2Sum = (mulRe.io.p.asUInt.resize(36 bits) + mulIm.io.p.asUInt.resize(36 bits))
  val powerU36 = RegNext(mag2Sum)

  // On hop 1, virtually seed every bin with packE6m12(hop0 noiseFloor) -> 0 extra clear cycles
  val spurCodeIn = Mux(hopCount === U(1, 32 bits), threshBoot.seedCodeE6m12, spurMem.io.rdData)
  val bgLin      = RegNext(FixedPointOps.unpackE6m12(spurCodeIn))

  // =========================================================================
  // 2. Cycle 3: Band/DC/Spur Mask, Spur Update, OS-CFAR Histogram, 1D Peak
  // =========================================================================
  val kCur      = pipeBoot.kD3
  val signedBin = Mux(kCur >= U(896, 11 bits), (kCur.intoSInt - S(1792, 12 bits)).resize(12 bits), kCur.intoSInt.resize(12 bits))
  val absBin    = signedBin.abs // UInt(12 bits)
  val centerBin = -io.csr.loOffsetBin
  val distModes = (signedBin.resize(13 bits) - centerBin.resize(13 bits)).abs

  val inModesBand = distModes <= io.csr.modesHalfBwBins.resize(13 bits)
  val inCfarBand  = absBin <= U(672, 12 bits) // +-3.000 MHz
  val inDcNotch   = io.csr.enableDcNotch && (absBin <= io.csr.dcNotchHalfBins.resize(12 bits))

  val modesMask = inModesBand && !inDcNotch
  val cfarMask  = inCfarBand && !inDcNotch

  val spurActive = io.csr.enableSpurBlank && (hopCount >= U(1, 32 bits)) && (noiseFloorReg > 0)
  val spurMasked = spurActive && ((bgLin << 8) > threshBoot.spurThreshX256)
  val searchMask = modesMask && !spurMasked
  val cfarValid  = cfarMask && !spurMasked

  // Per-bin CW spur writeback (clamp to 4x noiseFloor, min 16)
  val nfTimes4 = Mux(noiseFloorReg(35 downto 34).orR, U((BigInt(1) << 36) - 1, 36 bits), (noiseFloorReg |<< 2))
  val spurCap  = Mux(nfTimes4 < U(16, 36 bits), U(16, 36 bits), nfTimes4)
  val pClamped = Mux(powerU36 < spurCap, powerU36, spurCap)
  val bgDiff   = pClamped.intoSInt - bgLin.intoSInt // 37b signed
  val bgNextS  = bgLin.intoSInt + (bgDiff >> io.csr.spurAlphaShift)
  val bgNextU  = Mux(bgNextS < 0, U(0, 36 bits), bgNextS.asUInt.resize(36 bits))

  spurMem.io.wrEn   := vD3 && io.csr.enableSpurBlank && (hopCount >= U(1, 32 bits))
  spurMem.io.wrAddr := kCur
  spurMem.io.wrData := FixedPointOps.packE6m12(bgNextU)

  // CLZ + top-bit 74-bin OS-CFAR histogram (BOOT registers, cleared during 74-cycle end-of-hop scan)
  val histArea = new ClockingArea(bootCd) {
    val hist      = Vec(RegInit(U(0, 11 bits)), 74)
    val cfarCount = RegInit(U(0, 11 bits))
  }

  val pLz      = FixedPointOps.clzUInt(powerU36) // 0..36
  val pMsb     = (U(35, 6 bits) - pLz).resize(6 bits)
  val pNorm    = (powerU36 |<< pLz).resize(36 bits)
  val pHalfBit = pNorm(34) // 1 if mant >= 1.5 * 2^msb
  val pBucket  = Mux(powerU36 === 0, U(0, 7 bits), ((pMsb.resize(7 bits) |<< 1) + pHalfBit.asUInt.resize(7 bits) + U(1, 7 bits)))

  // Streaming 3-bin window & argmax state (BOOT domain)
  val peakBoot = new ClockingArea(bootCd) {
    val pBin0     = RegInit(U(0, 36 bits))
    val pBin1     = RegInit(U(0, 36 bits))
    val mBin0     = RegInit(False)
    val pPrev2    = RegInit(U(0, 36 bits))
    val pPrev1    = RegInit(U(0, 36 bits))
    val mPrev1    = RegInit(False)
    val p1791     = RegInit(U(0, 36 bits))
    val m1791     = RegInit(False)
    val bestValid = RegInit(False)
    val bestK     = RegInit(U(0, 11 bits))
    val bestPm    = RegInit(U(0, 36 bits))
    val bestP0    = RegInit(U(0, 36 bits))
    val bestPp    = RegInit(U(0, 36 bits))
    val hopWinSt  = RegInit(U(0, 48 bits))
  }

  // 3-hop history + persistence state
  case class HopSummary() extends Bundle {
    val winStart = UInt(48 bits)
    val kMax     = UInt(11 bits)
    val pM       = UInt(36 bits)
    val p0       = UInt(36 bits)
    val pP       = UInt(36 bits)
    val noise    = UInt(36 bits)
    val persist  = UInt(8 bits)
  }

  val hist3Boot = new ClockingArea(bootCd) {
    val h0 = Reg(HopSummary())
    val h1 = Reg(HopSummary())
    val h2 = Reg(HopSummary())
    h0.winStart init 0; h0.kMax init 0; h0.pM init 0; h0.p0 init 0; h0.pP init 0; h0.noise init 0; h0.persist init 0
    h1.winStart init 0; h1.kMax init 0; h1.pM init 0; h1.p0 init 0; h1.pP init 0; h1.noise init 0; h1.persist init 0
    h2.winStart init 0; h2.kMax init 0; h2.pM init 0; h2.p0 init 0; h2.pP init 0; h2.noise init 0; h2.persist init 0
    val persistRun     = RegInit(U(0, 8 bits))
    val persistLastBin = RegInit(U(2047, 11 bits))
  }

  // =========================================================================
  // 3. End-of-Hop 0-DSP Submodules (OS-CFAR Div, Parabolic Div, /7 Div, Thresh Mul)
  // =========================================================================
  val medDiv   = new FractionalRestoringDiv(16, 15)
  val parabDiv = new FractionalRestoringDiv(37, 15)
  val div7     = new IntegerRestoringDiv(26, 3)

  medDiv.io.start := False; medDiv.io.num := 0; medDiv.io.den := 1
  parabDiv.io.start := False; parabDiv.io.num := 0; parabDiv.io.den := 1
  div7.io.start := False; div7.io.num := 0; div7.io.den := U(7, 3 bits)

  // Parabolic bias-correction LUT (33 entries, Q1.15)
  val biasLutVec = Vec(RomGenerator.parabolicBiasLutQ15.map(v => U(v, 16 bits)))

  // Shared FSM working registers (BOOT domain)
  val fsmBoot = new ClockingArea(bootCd) {
    val scanIdx     = RegInit(U(0, 7 bits))
    val scanCum     = RegInit(U(0, 11 bits))
    val medFound    = RegInit(False)
    val medBucket   = RegInit(U(0, 7 bits))
    val medCumBef   = RegInit(U(0, 11 bits))
    val medCntB     = RegInit(U(1, 11 bits))
    val instNoise   = RegInit(U(1, 36 bits))

    // 16-cycle 0-DSP shift-add multiplier for thresholds (noiseFloor * multQ8)
    val mulBitIdx   = RegInit(U(0, 5 bits))
    val accSpur     = RegInit(U(0, 52 bits))
    val accPre      = RegInit(U(0, 52 bits))
    val accDet      = RegInit(U(0, 52 bits))
    val mulNfShift  = RegInit(U(0, 52 bits))

    // Candidate trigger calculation regs
    val candTriggered = RegInit(False)
    val parabNegNum   = RegInit(False) // True when p_m < p_p (+delta)
    val parabRawQ15   = RegInit(U(0, 15 bits))
    val deltaQ15      = RegInit(S(0, 16 bits))
    val freqNeg       = RegInit(False)
    val freqQ1_31     = RegInit(S(0, 32 bits))
    val log2NfQ8_8    = RegInit(S(0, 16 bits))
  }

  io.trigOut.valid                  := False
  io.trigOut.payload.startSampleCnt := (hist3Boot.h1.winStart - U(128, 48 bits))
  io.trigOut.payload.freqNormQ1_31  := fsmBoot.freqQ1_31
  io.trigOut.payload.log2NfQ8_8     := fsmBoot.log2NfQ8_8
  io.trigOut.payload.peakPowerU36   := hist3Boot.h1.p0
  io.trigOut.payload.noiseFloorU36  := hist3Boot.h1.noise
  io.noiseFloorU36                  := noiseFloorReg

  // Streaming bin capture during active hop
  val hopStreamDone = vD3 && (kCur === U(1791, 11 bits))
  when(vD3) {
    when(kCur === 0) {
      peakBoot.hopWinSt  := pipeBoot.wsD3
      peakBoot.pBin0     := powerU36
      peakBoot.mBin0     := searchMask
      peakBoot.bestValid := False
      peakBoot.bestK     := 0
      peakBoot.bestP0    := 0
      histArea.cfarCount := cfarValid.asUInt.resize(11 bits)
    } otherwise {
      when(cfarValid) {
        histArea.cfarCount := histArea.cfarCount + 1
      }
    }

    when(cfarValid) {
      histArea.hist(pBucket) := histArea.hist(pBucket) + 1
    }

    when(kCur === 1) {
      peakBoot.pBin1 := powerU36
    }

    when(kCur >= 2) {
      when(peakBoot.mPrev1 && (!peakBoot.bestValid || (peakBoot.pPrev1 > peakBoot.bestP0))) {
        peakBoot.bestValid := True
        peakBoot.bestK     := (kCur - U(1, 11 bits))
        peakBoot.bestPm    := peakBoot.pPrev2
        peakBoot.bestP0    := peakBoot.pPrev1
        peakBoot.bestPp    := powerU36
      }
    }

    when(kCur === U(1791, 11 bits)) {
      peakBoot.p1791 := powerU36
      peakBoot.m1791 := searchMask
    }

    peakBoot.pPrev2 := peakBoot.pPrev1
    peakBoot.pPrev1 := powerU36
    peakBoot.mPrev1 := searchMask
  }

  // End-of-Hop FSM (zero async reset: state reg uses minimal sync reset)
  val eohFsm = new StateMachine {
    val sIdle       = new State with EntryPoint
    val sWrap1791   = new State
    val sWrap0      = new State
    val sScanHist   = new State
    val sMedDivWait = new State
    val sUpdateNf   = new State
    val sThreshMul  = new State
    val sCheckPeak  = new State
    val sParabWait  = new State
    val sParabLut   = new State
    val sFreqDiv    = new State
    val sEmit       = new State

    sIdle.whenIsActive {
      when(hopStreamDone) {
        goto(sWrap1791)
      }
    }

    // Finish circular wraparound evaluation for bin 1791 (p_m=p[1790]=pPrev2, p_0=p1791, p_p=pBin0)
    sWrap1791.whenIsActive {
      when(peakBoot.m1791 && (!peakBoot.bestValid || (peakBoot.p1791 > peakBoot.bestP0))) {
        peakBoot.bestValid := True
        peakBoot.bestK     := U(1791, 11 bits)
        peakBoot.bestPm    := peakBoot.pPrev2
        peakBoot.bestP0    := peakBoot.p1791
        peakBoot.bestPp    := peakBoot.pBin0
      }
      goto(sWrap0)
    }

    // Finish circular wraparound evaluation for bin 0 (>= preserves np.argmax smallest-index tie-break)
    sWrap0.whenIsActive {
      when(peakBoot.mBin0 && (!peakBoot.bestValid || (peakBoot.pBin0 >= peakBoot.bestP0))) {
        peakBoot.bestValid := True
        peakBoot.bestK     := U(0, 11 bits)
        peakBoot.bestPm    := peakBoot.p1791
        peakBoot.bestP0    := peakBoot.pBin0
        peakBoot.bestPp    := peakBoot.pBin1
      }
      fsmBoot.scanIdx   := 0
      fsmBoot.scanCum   := 0
      fsmBoot.medFound  := False
      fsmBoot.medBucket := 0
      fsmBoot.medCumBef := 0
      fsmBoot.medCntB   := 1
      goto(sScanHist)
    }

    // Scan 74 histogram bins in 74 cycles, find median bucket, and clear histogram
    sScanHist.whenIsActive {
      val idx    = fsmBoot.scanIdx
      val cnt    = histArea.hist(idx)
      val target = (histArea.cfarCount >> 1)
      val nextC  = fsmBoot.scanCum + cnt
      when(!fsmBoot.medFound && (nextC > target)) {
        fsmBoot.medFound  := True
        fsmBoot.medBucket := idx
        fsmBoot.medCumBef := fsmBoot.scanCum
        fsmBoot.medCntB   := Mux(cnt === 0, U(1, 11 bits), cnt)
      }
      fsmBoot.scanCum    := nextC
      histArea.hist(idx) := U(0, 11 bits)

      when(idx === U(73, 7 bits)) {
        when(!fsmBoot.medFound || (fsmBoot.medBucket === 0) || (histArea.cfarCount === 0)) {
          fsmBoot.instNoise := U(1, 36 bits)
          goto(sUpdateNf)
        } otherwise {
          medDiv.io.start := True
          medDiv.io.num   := (target - fsmBoot.medCumBef).resize(16 bits)
          medDiv.io.den   := fsmBoot.medCntB.resize(16 bits)
          goto(sMedDivWait)
        }
      } otherwise {
        fsmBoot.scanIdx := idx + 1
      }
    }

    // Reconstruct half-octave median & scale by 181/128 (0 DSPs)
    sMedDivWait.whenIsActive {
      when(medDiv.io.done) {
        val bMinus1 = (fsmBoot.medBucket - U(1, 7 bits))
        val msbIdx  = bMinus1(6 downto 1) // 0..35
        val isUpper = bMinus1(0)
        val base    = (U(1, 36 bits) |<< msbIdx)
        val halfB   = (base >> 1)
        val loVal   = Mux(isUpper, base + halfB, base)
        val span    = Mux(halfB === 0, U(1, 36 bits), halfB)
        // fracQ15 (15b) * span -> exact shift-multiply via (span * fracQ15) >> 15
        // Since span = 2^(msbIdx-1) (a pure power of 2!), span * fracQ15 / 2^15 is a PURE SHIFT!!
        val fracPart = UInt(36 bits)
        when(msbIdx <= U(1, 6 bits)) {
          // span == 1 -> round(fracQ15 / 32768)
          fracPart := medDiv.io.quot(14).asUInt.resize(36 bits)
        } elsewhen (msbIdx < U(16, 6 bits)) {
          val rsh = (U(16, 6 bits) - msbIdx)
          fracPart := (medDiv.io.quot.resize(36 bits) >> rsh)
        } otherwise {
          val lsh = (msbIdx - U(16, 6 bits))
          fracPart := (medDiv.io.quot.resize(36 bits) |<< lsh)
        }
        val medEst = (loVal + fracPart).resize(36 bits)
        // 181 = 128 + 32 + 16 + 4 + 1 (0 DSPs)
        val medExt = medEst.resize(44 bits)
        val x181   = (medExt |<< 7) + (medExt |<< 5) + (medExt |<< 4) + (medExt |<< 2) + medExt
        val meanU  = ((x181 + U(64, 44 bits)) >> 7).resize(36 bits)
        fsmBoot.instNoise := Mux(meanU === 0, U(1, 36 bits), meanU)
        goto(sUpdateNf)
      }
    }

    // Burst-gated fractional leaky OS-CFAR noise floor update + 3-hop history shift
    sUpdateNf.whenIsActive {
      val shift = Mux(io.csr.osCfarAlphaShift > U(12, 4 bits), U(12, 4 bits), io.csr.osCfarAlphaShift)
      val burstActive = (noiseFloorReg > 0) && (peakBoot.bestP0 > threshBoot.preThreshU36)

      val nextNf  = UInt(36 bits)
      val nextAcc = UInt(48 bits)
      nextNf  := noiseFloorReg
      nextAcc := noiseFloorAcc

      when((hopCount === 0) || (noiseFloorReg === 0)) {
        nextNf    := fsmBoot.instNoise
        nextAcc   := (fsmBoot.instNoise.resize(48 bits) |<< shift)
        quietHops := U(1, 16 bits)
      } elsewhen (!burstActive) {
        val twiceNf = Mux(noiseFloorReg(35), U((BigInt(1) << 36) - 1, 36 bits), (noiseFloorReg |<< 1))
        val clamped = Mux(fsmBoot.instNoise < twiceNf, fsmBoot.instNoise, twiceNf)
        val diffS   = clamped.intoSInt - noiseFloorReg.intoSInt // 37b signed
        val stepS   = SInt(49 bits)
        when((quietHops < U(32, 16 bits)) && (shift > U(3, 4 bits))) {
          val fShift = (shift - U(3, 4 bits))
          stepS := (diffS.resize(49 bits) |<< fShift)
        } otherwise {
          stepS := diffS.resize(49 bits)
        }
        val accSumS = noiseFloorAcc.intoSInt + stepS
        val accCl   = Mux(accSumS < 0, U(0, 48 bits), accSumS.asUInt.resize(48 bits))
        val halfS   = Mux(shift === 0, U(0, 48 bits), (U(1, 48 bits) |<< (shift - 1)))
        val nfCand  = ((accCl + halfS) >> shift).resize(36 bits)
        nextAcc := accCl
        nextNf  := Mux(nfCand === 0, U(1, 36 bits), nfCand)
        when(quietHops < U(65535, 16 bits)) { quietHops := quietHops + 1 }
      }

      noiseFloorReg := nextNf
      noiseFloorAcc := nextAcc
      when(hopCount === 0) {
        threshBoot.seedCodeE6m12 := FixedPointOps.packE6m12(nextNf)
      }

      // Start 16-cycle 0-DSP threshold multiplication using updated nextNf
      fsmBoot.mulBitIdx  := 0
      fsmBoot.accSpur    := 0
      fsmBoot.accPre     := 0
      fsmBoot.accDet     := 0
      fsmBoot.mulNfShift := nextNf.resize(52 bits)
      goto(sThreshMul)
    }

    // 16-cycle 0-DSP shift-add multiplies for spur/pre/det thresholds
    sThreshMul.whenIsActive {
      val bIdx = fsmBoot.mulBitIdx(3 downto 0)
      when(io.csr.spurMultQ8(bIdx)) { fsmBoot.accSpur := fsmBoot.accSpur + fsmBoot.mulNfShift }
      when(io.csr.preMultQ8(bIdx)) { fsmBoot.accPre := fsmBoot.accPre + fsmBoot.mulNfShift }
      when(io.csr.detMultQ8(bIdx)) { fsmBoot.accDet := fsmBoot.accDet + fsmBoot.mulNfShift }
      fsmBoot.mulNfShift := (fsmBoot.mulNfShift |<< 1)

      when(fsmBoot.mulBitIdx === U(15, 5 bits)) {
        goto(sCheckPeak)
      } otherwise {
        fsmBoot.mulBitIdx := fsmBoot.mulBitIdx + 1
      }
    }

    // Latch thresholds, update persistence + 3-hop history, test 1D local time-max
    sCheckPeak.whenIsActive {
      threshBoot.spurThreshX256 := fsmBoot.accSpur
      val newPreThresh = (fsmBoot.accPre >> 8).resize(36 bits)
      val newDetThresh = (fsmBoot.accDet >> 8).resize(36 bits)
      threshBoot.preThreshU36 := newPreThresh
      threshBoot.detThreshU36 := newDetThresh

      // Persistence run tracking (matching stage2_detector.py lines 302-312)
      val kDiffRaw = (peakBoot.bestK.intoSInt - hist3Boot.persistLastBin.intoSInt).abs
      val kDiffWrap = Mux(kDiffRaw > U(896, 12 bits), (U(1792, 12 bits) - kDiffRaw), kDiffRaw)
      val nextPersist = UInt(8 bits)
      when(peakBoot.bestP0 > newPreThresh) {
        when((hist3Boot.persistLastBin < U(1792, 11 bits)) && (kDiffWrap <= U(2, 12 bits))) {
          nextPersist := Mux(hist3Boot.persistRun === U(255, 8 bits), U(255, 8 bits), hist3Boot.persistRun + 1)
        } otherwise {
          nextPersist := U(1, 8 bits)
        }
        hist3Boot.persistLastBin := peakBoot.bestK
      } otherwise {
        nextPersist              := U(0, 8 bits)
        hist3Boot.persistLastBin := U(2047, 11 bits)
      }
      hist3Boot.persistRun := nextPersist

      // Shift 3-hop history: h0=prev2, h1=cand, h2=curr
      val newCurr = HopSummary()
      newCurr.winStart := peakBoot.hopWinSt
      newCurr.kMax     := peakBoot.bestK
      newCurr.pM       := peakBoot.bestPm
      newCurr.p0       := peakBoot.bestP0
      newCurr.pP       := peakBoot.bestPp
      newCurr.noise    := noiseFloorReg
      newCurr.persist  := nextPersist

      // Check local time-max on candidate = current h2 (which becomes h1 on this edge!)
      // prev2 = current h1, cand = current h2, curr = newCurr
      val prev2 = hist3Boot.h1
      val cand  = hist3Boot.h2

      // Shift registers
      hist3Boot.h0 := hist3Boot.h1
      hist3Boot.h1 := hist3Boot.h2
      hist3Boot.h2 := newCurr

      hopCount := hopCount + 1
      when(histCount < U(3, 2 bits)) { histCount := histCount + 1 }

      // Evaluate local time-max when we already had >= 2 prior hops (so now 3 hops)
      // Note: use cand.noise * detMultQ8 >> 8? Since noiseFloorReg changes <= 0.8%/hop,
      // newDetThresh matches cand's detThresh within <0.03 dB (or we can use previous latched detThresh!).
      // Actually threshBoot.detThreshU36 STILL HOLDS the previous hop's detThresh (cand's exact detThresh!) right here!
      val candDetThresh = threshBoot.detThreshU36
      val isLocalMax    = (histCount >= U(2, 2 bits)) &&
        (cand.p0 > candDetThresh) &&
        (cand.p0 >= prev2.p0) &&
        (cand.p0 > newCurr.p0) &&
        (cand.winStart >= U(128, 48 bits))

      val currNearCand = (newCurr.kMax.intoSInt - cand.kMax.intoSInt).abs <= U(2, 12 bits)
      val maxPersist   = Mux(currNearCand && (newCurr.persist > cand.persist), newCurr.persist, cand.persist)
      val persistOk    = (io.csr.minPersistHops <= U(1, 4 bits)) || (maxPersist >= io.csr.minPersistHops.resize(8 bits))

      when(isLocalMax && persistOk) {
        // Compute parabolic numerator & denominator for cand (which is now in hist3Boot.h1 next cycle)
        val numS = cand.pM.intoSInt - cand.pP.intoSInt // 37b signed
        val denS = ((cand.pM.resize(38 bits).intoSInt - (cand.p0.resize(38 bits).intoSInt |<< 1) + cand.pP.resize(38 bits).intoSInt) |<< 1)
        fsmBoot.log2NfQ8_8 := FixedPointOps.pwlLog2Q8_8(cand.noise)
        when(denS >= 0) {
          fsmBoot.deltaQ15 := S(0, 16 bits)
          // Skip parabolic division, jump straight to frequency /7 conversion
          val candSignedBin = Mux(cand.kMax >= U(896, 11 bits), (cand.kMax.intoSInt - S(1792, 12 bits)).resize(12 bits), cand.kMax.intoSInt.resize(12 bits))
          val numQ15        = (candSignedBin.resize(27 bits) |<< 15)
          fsmBoot.freqNeg := numQ15 < 0
          div7.io.start   := True
          div7.io.num     := numQ15.abs.resize(26 bits)
          div7.io.den     := U(7, 3 bits)
          goto(sFreqDiv)
        } otherwise {
          fsmBoot.parabNegNum := numS < 0
          val absNum = numS.abs.resize(37 bits)
          val absDen = (-denS).asUInt.resize(37 bits)
          parabDiv.io.start := True
          parabDiv.io.num   := absNum
          parabDiv.io.den   := absDen
          goto(sParabWait)
        }
      } otherwise {
        goto(sIdle)
      }
    }

    sParabWait.whenIsActive {
      when(parabDiv.io.done) {
        val rawQ15 = Mux(parabDiv.io.quot > U(16384, 15 bits), U(16384, 15 bits), parabDiv.io.quot)
        fsmBoot.parabRawQ15 := rawQ15
        goto(sParabLut)
      }
    }

    sParabLut.whenIsActive {
      val raw   = fsmBoot.parabRawQ15 // 0..16384
      val idx   = (raw >> 9).resize(6 bits) // 0..32
      val frac  = raw(8 downto 0) // 0..511
      val idxCl = Mux(idx >= U(32, 6 bits), U(31, 6 bits), idx)
      val y0    = biasLutVec(idxCl.resize(6 bits))
      val y1    = biasLutVec((idxCl + U(1, 6 bits)).resize(6 bits))
      val diff  = (y1 - y0).resize(11 bits)
      val prod  = (diff * frac) // 20 bits (tiny 11x9 LUT mult, 0 DSPs)
      val corrU = Mux(idx >= U(32, 6 bits), biasLutVec(U(32, 6 bits)), y0 + ((prod + U(256, 20 bits)) >> 9).resize(16 bits))
      val dQ15  = Mux(fsmBoot.parabNegNum, corrU.asSInt, -corrU.asSInt)
      fsmBoot.deltaQ15 := dQ15

      // Now divide |(signedBin << 15) + deltaQ15| * 256 by 7 -> exact Q1.31!
      // Note: |(signedBin << 15) + deltaQ15| <= 896 * 32768 = 29,360,128 (< 2^25), so << 8 needs 33 bits!
      // Instead, divide |(signedBin << 15) + deltaQ15| (25b) by 7 first: q_int (25b), r_int (0..6),
      // then freq = (q_int << 8) + round((r_int << 8) / 7) using a tiny 7-entry constant table!!
      val candK     = hist3Boot.h1.kMax
      val signedB   = Mux(candK >= U(896, 11 bits), (candK.intoSInt - S(1792, 12 bits)).resize(12 bits), candK.intoSInt.resize(12 bits))
      val numQ15    = (signedB.resize(27 bits) |<< 15) + dQ15.resize(27 bits)
      fsmBoot.freqNeg := numQ15 < 0
      div7.io.start   := True
      div7.io.num     := numQ15.abs.resize(26 bits)
      div7.io.den     := U(7, 3 bits)
      goto(sFreqDiv)
    }

    sFreqDiv.whenIsActive {
      when(div7.io.done) {
        // Exact round((num_q15 * 256) / 7) = (quot << 8) + round(rem * 256 / 7)
        // rem in 0..6: round(r * 256 / 7) = [0, 37, 73, 110, 146, 183, 219]
        val remTable = Vec(Seq(0, 37, 73, 110, 146, 183, 219, 0).map(v => U(v, 9 bits)))
        val magQ31   = ((div7.io.quot.resize(34 bits) |<< 8) + remTable(div7.io.rem).resize(34 bits))
        val signedQ  = Mux(fsmBoot.freqNeg, -magQ31.intoSInt, magQ31.intoSInt)
        fsmBoot.freqQ1_31 := FixedPointOps.satSigned(signedQ, 32)
        goto(sEmit)
      }
    }

    sEmit.whenIsActive {
      io.trigOut.valid := True
      goto(sIdle)
    }

    always {
      when(io.csr.softReset) {
        goto(sIdle)
      }
    }
  }

  when(io.csr.softReset) {
    hopCount      := 0
    quietHops     := 0
    noiseFloorReg := 0
    noiseFloorAcc := 0
    histCount     := 0
  }
}
