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

  // Minimal sync valid pipeline (5 cycles to Stage 2 streaming capture for 128+ MHz)
  val vD1 = RegInit(False)
  val vD2 = RegInit(False)
  val vD3 = RegInit(False)
  val vD4 = RegInit(False)
  val vD5 = RegInit(False)
  when(io.csr.softReset) {
    vD1 := False; vD2 := False; vD3 := False; vD4 := False; vD5 := False
  } otherwise {
    vD1 := io.inValid; vD2 := vD1; vD3 := vD2; vD4 := vD3; vD5 := vD4
  }

  val pipeBoot = new ClockingArea(bootCd) {
    val kD1  = RegNext(io.inBinK, init = U(0, 11 bits))
    val kD2  = RegNext(kD1, init = U(0, 11 bits))
    val kD3  = RegNext(kD2, init = U(0, 11 bits))
    val kD4  = RegNext(kD3, init = U(0, 11 bits))
    val kD5  = RegNext(kD4, init = U(0, 11 bits))
    val wsD1 = RegNext(io.inWinStart, init = U(0, 48 bits))
    val wsD2 = RegNext(wsD1, init = U(0, 48 bits))
    val wsD3 = RegNext(wsD2, init = U(0, 48 bits))
    val wsD4 = RegNext(wsD3, init = U(0, 48 bits))
    val wsD5 = RegNext(wsD4, init = U(0, 48 bits))
    val wsD6 = RegNext(wsD5, init = U(0, 48 bits))
  }

  // Acquisition state (minimal sync reset + softReset)
  val hopCount      = RegInit(U(0, 32 bits))
  val quietHops     = RegInit(U(0, 16 bits))
  val noiseFloorReg = RegInit(U(0, 36 bits))
  val noiseFloorAcc = RegInit(U(0, 48 bits)) // Q36.<shift>, shift <= 12
  val histCount     = RegInit(U(0, 2 bits))  // 0..3 hops accumulated in 3-hop history

  // Pre-registered 1-bit hop/spur status flags (nfNonZeroReg set directly on update; eliminates 36b OR-reduce!)
  val hopIs1Reg     = RegNext(hopCount === U(1, 32 bits), init = False)
  val hopGe1Reg     = RegNext(hopCount >= U(1, 32 bits), init = False)
  val nfNonZeroReg  = RegInit(False)
  val spurActiveReg = RegNext(io.csr.enableSpurBlank && hopGe1Reg && nfNonZeroReg, init = False)
  val spurWrEnOkReg = RegNext(io.csr.enableSpurBlank && hopGe1Reg, init = False)

  // Latched 0-DSP threshold products updated once per hop
  val threshBoot = new ClockingArea(bootCd) {
    val spurThreshX256 = RegInit(U(0, 52 bits))
    val preThreshU36   = RegInit(U(0, 36 bits))
    val detThreshU36   = RegInit(U(0, 36 bits))
    val seedCodeE6m12  = RegInit(U(0, 18 bits))
    val spurCapReg     = RegInit(U(16, 36 bits))
  }

  // Cycle 1 -> 4: Pipelined geometric bin masks (1 carry/cycle, arrives aligned with Cycle 5 vD5)
  val k1          = pipeBoot.kD1
  val signedBinD2 = RegNext(
    Mux(k1 >= U(896, 11 bits), (k1.intoSInt - S(1792, 12 bits)).resize(12 bits), k1.intoSInt.resize(12 bits)),
    init = S(0, 12 bits),
  )
  val absBinD3    = RegNext(signedBinD2.abs, init = U(0, 12 bits))
  val distModesD3 = RegNext((signedBinD2.resize(13 bits) + io.csr.loOffsetBin.resize(13 bits)).abs, init = U(0, 13 bits))
  val inDcNotch3  = io.csr.enableDcNotch && (absBinD3 <= io.csr.dcNotchHalfBins.resize(12 bits))

  // Cycle 2 -> 3: Register exact 36-bit Mag^2 & muxed spur E6M12 code
  val mag2Sum = (mulRe.io.p.asUInt.resize(36 bits) + mulIm.io.p.asUInt.resize(36 bits))
  val powerD3 = RegNext(mag2Sum)

  // On hop 1, virtually seed every bin with packE6m12(hop0 noiseFloor) -> 0 extra clear cycles
  val spurCodeD3 = RegNext(Mux(hopIs1Reg, threshBoot.seedCodeE6m12, spurMem.io.rdData))

  // Cycle 3 -> 4: Unpack E6M12, CLZ(power), geometric mask compares
  val bgLinD4     = RegNext(FixedPointOps.unpackE6m12(spurCodeD3))
  val powerD4     = RegNext(powerD3)
  val modesMaskD4 = RegNext((distModesD3 <= io.csr.modesHalfBwBins.resize(13 bits)) && !inDcNotch3, init = False)
  val cfarMaskD4  = RegNext((absBinD3 <= U(672, 12 bits)) && !inDcNotch3, init = False)

  // Cycle 4 -> 5: 44-bit spur threshold compare registered into 1-bit spurMaskedD5
  val spurMaskedD5 = RegNext(spurActiveReg && ((bgLinD4 << 8) > threshBoot.spurThreshX256), init = False)
  val powerU36     = RegNext(powerD4)
  val modesMaskD5  = RegNext(modesMaskD4, init = False)
  val cfarMaskD5   = RegNext(cfarMaskD4, init = False)

  // =========================================================================
  // 2. Cycle 5: 1-LUT Band/DC/Spur Mask, Spur Update, OS-CFAR Histogram, 1D Peak
  // =========================================================================
  val kCur       = pipeBoot.kD5
  val searchMask = modesMaskD5 && !spurMaskedD5
  val cfarValid  = cfarMaskD5 && !spurMaskedD5

  // Per-bin CW spur writeback (pipelined Cycle 3->4->5->6->7 for 128+ MHz, zero hazard)
  val pClampedC3 = Mux(powerD3 < threshBoot.spurCapReg, powerD3, threshBoot.spurCapReg)

  val spurWrEnD4 = RegInit(False)
  val spurWrEnD5 = RegInit(False)
  val spurWrEnD6 = RegInit(False)
  val spurWrEnD7 = RegInit(False)
  val spurWrEnD8 = RegInit(False)
  val spurWrEnD9  = RegInit(False)
  val spurWrEnD10 = RegInit(False)
  val spurWrEnD11 = RegInit(False)
  val spurWrEnD12 = RegInit(False)
  val histEnD6    = RegInit(False)
  val histEnD7    = RegInit(False)
  val kZeroD6     = RegInit(False)
  when(io.csr.softReset) {
    spurWrEnD4  := False
    spurWrEnD5  := False
    spurWrEnD6  := False
    spurWrEnD7  := False
    spurWrEnD8  := False
    spurWrEnD9  := False
    spurWrEnD10 := False
    spurWrEnD11 := False
    spurWrEnD12 := False
    histEnD6    := False
    histEnD7    := False
    kZeroD6     := False
  } otherwise {
    spurWrEnD4  := vD3 && spurWrEnOkReg
    spurWrEnD5  := spurWrEnD4
    spurWrEnD6  := spurWrEnD5
    spurWrEnD7  := spurWrEnD6
    spurWrEnD8  := spurWrEnD7
    spurWrEnD9  := spurWrEnD8
    spurWrEnD10 := spurWrEnD9
    spurWrEnD11 := spurWrEnD10
    spurWrEnD12 := spurWrEnD11
    histEnD6    := vD5 && cfarValid
    histEnD7    := histEnD6
    kZeroD6     := vD5 && (kCur === 0)
  }

  val pLzC3 = FixedPointOps.clzUInt(powerD3) // O(log2 W) tree CLZ

  val spurPipeBoot = new ClockingArea(bootCd) {
    val pClampD4    = RegNext(pClampedC3, init = U(0, 36 bits))
    val bgLinD5     = RegNext(bgLinD4, init = U(0, 36 bits))
    val bgDiffD5    = RegNext(pClampD4.intoSInt - bgLinD4.intoSInt, init = S(0, 37 bits))
    val kD6         = RegNext(pipeBoot.kD5, init = U(0, 11 bits))
    val bgLinD6     = RegNext(bgLinD5, init = U(0, 36 bits))
    val bgStepD6    = RegNext((bgDiffD5 >> io.csr.spurAlphaShift).resize(37 bits), init = S(0, 37 bits))
    val kD7         = RegNext(kD6, init = U(0, 11 bits))
    val bgNextD7    = RegInit(U(0, 36 bits))
    val kD8         = RegNext(kD7, init = U(0, 11 bits))
    val bgNextD8    = RegNext(bgNextD7, init = U(0, 36 bits))
    // 2-stage zero-adder 36-bit CLZ for bgNext
    val bgClz1D8    = RegNext(FixedPointOps.clz36Stage1(bgNextD7))
    val kD9         = RegNext(kD8, init = U(0, 11 bits))
    val bgNextD9    = RegNext(bgNextD8, init = U(0, 36 bits))
    val bgLzD9      = RegNext(FixedPointOps.clz36Stage2(bgClz1D8), init = U(36, 6 bits))
    val kD10        = RegNext(kD9, init = U(0, 11 bits))
    val bgNextD10   = RegNext(bgNextD9, init = U(0, 36 bits))
    val bgExpD10    = RegNext((U(24, 6 bits) - bgLzD9).resize(6 bits), init = U(0, 6 bits))
    val bgSubD10    = RegNext(bgNextD9(35 downto 12) === 0, init = True)
    // 2-stage coarse (0/8/16/24 bit-slice) -> fine (0..7) shift for spurCode (cuts 7.99 ns spurCodeD11!)
    val kD11        = RegNext(kD10, init = U(0, 11 bits))
    val bgExpD11    = RegNext(bgExpD10, init = U(0, 6 bits))
    val bgSubD11    = RegNext(bgSubD10, init = True)
    val bgLow18D11  = RegNext(bgNextD10(17 downto 0), init = U(0, 18 bits))
    val bgCoarseD11 = RegNext(
      bgExpD10(4 downto 3).mux(
        U(0, 2 bits) -> bgNextD10,
        U(1, 2 bits) -> bgNextD10(35 downto 8).resize(36 bits),
        U(2, 2 bits) -> bgNextD10(35 downto 16).resize(36 bits),
        default      -> bgNextD10(35 downto 24).resize(36 bits),
      ),
      init = U(0, 36 bits),
    )
    val kD12        = RegNext(kD11, init = U(0, 11 bits))
    val spurCodeD12 = RegNext(
      Mux(bgSubD11, bgLow18D11, bgExpD11 @@ (bgCoarseD11 >> bgExpD11(2 downto 0))(11 downto 0)),
      init = U(0, 18 bits),
    )
    val histPowD4   = RegNext(powerD3, init = U(0, 36 bits))
    val histLzD4    = RegNext(pLzC3, init = U(36, 6 bits))
    // Split 36b shift from bucket add+histScanMode mux
    val pMsbD5      = RegNext((U(35, 6 bits) - histLzD4).resize(6 bits), init = U(0, 6 bits))
    val pZeroD5     = RegNext(histPowD4 === 0, init = True)
    val pHalfBitD5  = RegNext((histPowD4 |<< histLzD4)(34), init = False)
    val histRdAddrR = RegInit(U(0, 7 bits)) // Direct FF -> histMem.readSync (0 LUT/0 CCU before DPRAM!)
    val pBucketD7   = RegNext(histRdAddrR, init = U(0, 7 bits))
  }

  val bgNextSC6 = spurPipeBoot.bgLinD6.intoSInt + spurPipeBoot.bgStepD6
  spurPipeBoot.bgNextD7 := Mux(bgNextSC6 < 0, U(0, 36 bits), bgNextSC6.asUInt.resize(36 bits))

  spurMem.io.wrEn   := spurWrEnD12
  spurMem.io.wrAddr := spurPipeBoot.kD12
  spurMem.io.wrData := spurPipeBoot.spurCodeD12

  // CLZ + top-bit 74-bin OS-CFAR histogram in portable distributed LUT-RAM (0 DP16KD, eliminates 74-way FF crossbar)
  val histMem = Mem(UInt(11 bits), 128)
  histMem.addAttribute("ram_style", "distributed")
  histMem.addAttribute("ramstyle", "MLAB")

  val histInitDone = RegInit(False)
  val histInitIdx  = RegInit(U(0, 7 bits))
  when(io.csr.softReset) {
    histInitDone := False
    histInitIdx  := 0
  } elsewhen (!histInitDone) {
    when(histInitIdx === U(73, 7 bits)) {
      histInitDone := True
    } otherwise {
      histInitIdx := histInitIdx + 1
    }
  }

  val histArea = new ClockingArea(bootCd) {
    val cfarCount = RegInit(U(0, 11 bits))
    val wr1Addr   = RegInit(U(0, 7 bits))
    val wr1Data   = RegInit(U(0, 11 bits))
    val wr2Addr   = RegInit(U(0, 7 bits))
    val wr2Data   = RegInit(U(0, 11 bits))
  }
  val histWr1En     = RegInit(False)
  val histWr2En     = RegInit(False)
  val histScanMode  = RegInit(False)
  val histClearEn   = False
  val histClearAddr = U(0, 7 bits)
  val histRdSync    = histMem.readSync(address = spurPipeBoot.histRdAddrR, readUnderWrite = dontCare)
  val histFwd1      = histWr1En && (histArea.wr1Addr === spurPipeBoot.pBucketD7)
  val histFwd2      = histWr2En && (histArea.wr2Addr === spurPipeBoot.pBucketD7)
  val histDoClear   = !histInitDone || histClearEn
  val histNextAddr  = Mux(!histInitDone, histInitIdx, Mux(histClearEn, histClearAddr, spurPipeBoot.pBucketD7))
  val histNextEn    = histDoClear || histEnD7
  // Compute +1 in PARALLEL with histFwd1/histFwd2 compares (cuts 7.89 ns wr1Data!)
  val histIncData   = Mux(histFwd1, histArea.wr1Data + U(1, 11 bits), Mux(histFwd2, histArea.wr2Data + U(1, 11 bits), histRdSync + U(1, 11 bits)))
  val histNextData  = Mux(histDoClear, U(0, 11 bits), histIncData)

  // Direct registered write port -> histMem.WD (cuts 10.80 ns DPRAM.WD path to ~3 ns!)
  when(io.csr.softReset) {
    histWr1En    := False
    histWr2En    := False
    histScanMode := False
  } otherwise {
    histWr1En := histNextEn
    histWr2En := histWr1En
  }
  histArea.wr1Addr := histNextAddr
  histArea.wr1Data := histNextData
  histArea.wr2Addr := histArea.wr1Addr
  histArea.wr2Data := histArea.wr1Data
  histMem.write(address = histArea.wr1Addr, data = histArea.wr1Data, enable = histWr1En)

  // Update cfarCount cleanly from registered kZeroD6 / histEnD6 (cuts 9.23 ns cfarCount.CE!)
  when(kZeroD6) {
    histArea.cfarCount := histEnD6.asUInt.resize(11 bits)
  } elsewhen (histEnD6) {
    histArea.cfarCount := histArea.cfarCount + 1
  }

  val pBucketW5 = Mux(
    spurPipeBoot.pZeroD5,
    U(0, 7 bits),
    ((spurPipeBoot.pMsbD5.resize(7 bits) |<< 1) + spurPipeBoot.pHalfBitD5.asUInt.resize(7 bits) + U(1, 7 bits)),
  )
  when(!histScanMode) {
    spurPipeBoot.histRdAddrR := pBucketW5
  }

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
  when(kZeroD6) {
    peakBoot.hopWinSt := pipeBoot.wsD6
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

  // Parabolic bias-correction LUT (33 entries, Q1.15) + precomputed 32-entry diff LUT (0 subtractor!)
  val biasLutVec     = Vec(RomGenerator.parabolicBiasLutQ15.map(v => U(v, 16 bits)))
  val biasDiffLutVec = Vec((0 until 32).map(i => U(RomGenerator.parabolicBiasLutQ15(i + 1) - RomGenerator.parabolicBiasLutQ15(i), 11 bits)))

  // Shared FSM working registers (BOOT domain)
  val fsmBoot = new ClockingArea(bootCd) {
    // End-of-hop wraparound best peak copy (decouples eohFsm completely from streaming peakBoot.best*!)
    val finBestValid = RegInit(False)
    val finBestK     = RegInit(U(0, 11 bits))
    val finBestPm    = RegInit(U(0, 36 bits))
    val finBestP0    = RegInit(U(0, 36 bits))
    val finBestPp    = RegInit(U(0, 36 bits))

    val scanIdx     = RegInit(U(0, 7 bits))
    val scanCntReg  = RegInit(U(0, 11 bits))
    val scanCntPrev = RegInit(U(0, 11 bits))
    val scanCum     = RegInit(U(0, 11 bits))
    val scanCumPrev = RegInit(U(0, 11 bits))
    val scanEnA     = RegInit(False)
    val scanEnB     = RegInit(False)
    val scanEnC     = RegInit(False)
    val medFound    = RegInit(False)
    val medBucket   = RegInit(U(0, 7 bits))
    val medCumBef   = RegInit(U(0, 11 bits))
    val medCntB     = RegInit(U(1, 11 bits))
    val instNoise   = RegInit(U(1, 36 bits))

    // 16-cycle 0-DSP shift-add multiplier for thresholds (pre-registered bit enables cut 156-bit CE mux!)
    val mulBitIdx   = RegInit(U(0, 5 bits))
    val mulSpurEnR  = RegInit(False)
    val mulPreEnR   = RegInit(False)
    val mulDetEnR   = RegInit(False)
    val accSpur     = RegInit(U(0, 52 bits))
    val accPre      = RegInit(U(0, 52 bits))
    val accDet      = RegInit(U(0, 52 bits))
    val mulNfShift  = RegInit(U(0, 52 bits))

    // Candidate trigger & pipelined OS-CFAR/log2/parab regs
    val wrap1791Win   = RegInit(False)
    val wrap0Win      = RegInit(False)
    val medSkipR      = RegInit(True)
    val medNumR       = RegInit(U(0, 16 bits))
    val medQuotReg    = RegInit(U(0, 15 bits))
    val medMsbIdxReg  = RegInit(U(0, 6 bits))
    val medIsUpperReg = RegInit(False)
    val medShModeReg  = RegInit(U(0, 2 bits)) // 0: <=1, 1: rsh, 2: lsh
    val medShAmtReg   = RegInit(U(0, 5 bits))
    val medLoVal      = RegInit(U(0, 36 bits))
    val medFracPart   = RegInit(U(0, 36 bits))
    val medEstReg     = RegInit(U(1, 36 bits))
    val med181A       = RegInit(U(0, 44 bits))
    val med181B       = RegInit(U(0, 44 bits))
    val med181SumR    = RegInit(U(0, 44 bits))
    val burstActiveR  = RegInit(False)
    val nfInitCondR   = RegInit(True)
    val nfClamped     = RegInit(U(1, 36 bits))
    val nfDiffS       = RegInit(S(0, 37 bits))
    val nfFastShift   = RegInit(U(0, 4 bits))
    val nfStepS       = RegInit(S(0, 49 bits))
    val nfInitCoarseR = RegInit(U(0, 48 bits))
    val nfInitShiftR  = RegInit(U(0, 48 bits))
    val nfAccSumS     = RegInit(S(0, 49 bits))
    val nfAccCand     = RegInit(U(0, 48 bits))
    val nfHalfCand    = RegInit(U(0, 48 bits))
    val nfBiasedAcc   = RegInit(U(0, 48 bits))
    val nfShiftedR    = RegInit(U(1, 36 bits))
    val nfShiftCand   = RegInit(U(7, 4 bits))
    val nfDoUpdate    = RegInit(False)
    val nfIsInit      = RegInit(False)
    val nfClz1        = Reg(FixedPointOps.Clz36Stage1())
    nfClz1.any init 0; nfClz1.lz0 init 0; nfClz1.lz1 init 0; nfClz1.lz2 init 0; nfClz1.lz3 init 0; nfClz1.lz4 init 0
    val nfLzReg       = RegInit(U(36, 6 bits))
    val nfExpReg      = RegInit(U(0, 6 bits))
    val nfSubReg      = RegInit(True)
    val nfCoarseShR   = RegInit(U(0, 36 bits))

    val kDiffRawReg   = RegInit(U(0, 12 bits))
    val candKDiffS    = RegInit(S(0, 12 bits))
    val bestGtPreR    = RegInit(False)
    val nearPrevR     = RegInit(False)
    val lastBinValidR = RegInit(False)
    val candCmpDet    = RegInit(False)
    val candCmpPrev   = RegInit(False)
    val candCmpNext   = RegInit(False)
    val candCmpWin    = RegInit(False)
    val candLocalMax  = RegInit(False)
    val candNearReg   = RegInit(False)
    val candAccept    = RegInit(False)
    val candNoise     = RegInit(U(1, 36 bits))
    val candNoiseLz   = RegInit(U(36, 6 bits))
    val log2NormReg   = RegInit(U(0, 36 bits))
    val log2IsZero    = RegInit(False)
    val log2K         = RegInit(U(0, 8 bits))
    val log2Y0        = RegInit(U(0, 13 bits))
    val log2Diff      = RegInit(U(0, 9 bits))
    val log2Sub       = RegInit(U(0, 8 bits))
    val log2MulLo     = RegInit(U(0, 17 bits))
    val log2MulHi     = RegInit(U(0, 17 bits))
    val log2Frac12    = RegInit(U(0, 14 bits))

    val parabNumS     = RegInit(S(0, 37 bits))
    val parabDenS     = RegInit(S(0, 39 bits))
    val parabAbsNum   = RegInit(U(0, 37 bits))
    val parabAbsDen   = RegInit(U(1, 37 bits))
    val parabNegNum   = RegInit(False) // True when p_m < p_p (+delta)
    val parabRawQ15   = RegInit(U(0, 15 bits))
    val parabIdxGe32  = RegInit(False)
    val parabY0       = RegInit(U(0, 16 bits))
    val parabMulDiff  = RegInit(U(0, 11 bits))
    val parabMulShift = RegInit(U(0, 20 bits))
    val parabMulFrac  = RegInit(U(0, 9 bits))
    val parabMulIdx   = RegInit(U(0, 4 bits))
    val parabMulAcc   = RegInit(U(0, 20 bits))
    val parabCorrU    = RegInit(U(0, 16 bits))
    val parabDQ15Reg  = RegInit(S(0, 16 bits))
    val parabNumQ15   = RegInit(S(0, 27 bits))

    val div7Num       = RegInit(U(0, 26 bits))
    val freqNeg       = RegInit(False)
    val freqMagQ31    = RegInit(U(0, 34 bits))
    val freqSignedR   = RegInit(S(0, 35 bits))
    val freqQ1_31     = RegInit(S(0, 32 bits))
    val log2NfQ8_8    = RegInit(S(0, 16 bits))

    val trigPayload   = Reg(Stage2Trigger())
    trigPayload.startSampleCnt init 0
    trigPayload.freqNormQ1_31 init 0
    trigPayload.log2NfQ8_8 init 0
    trigPayload.peakPowerU36 init 0
    trigPayload.noiseFloorU36 init 0
  }

  val trigValidReg = RegInit(False)
  trigValidReg := False
  when(io.csr.softReset) {
    trigValidReg := False
  }

  io.trigOut.valid   := trigValidReg
  io.trigOut.payload := fsmBoot.trigPayload
  io.noiseFloorU36   := noiseFloorReg

  // Streaming bin capture during active hop (histMem, cfarCount & hopWinSt updated at D6/D7 above)
  val hopStreamDone = vD5 && (kCur === U(1791, 11 bits))
  when(vD5) {
    when(kCur === 0) {
      peakBoot.pBin0     := powerU36
      peakBoot.mBin0     := searchMask
      peakBoot.bestValid := False
      peakBoot.bestK     := 0
      peakBoot.bestP0    := 0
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

  // End-of-Hop FSM (pipelined for 128+ MHz on ECP5; zero async reset)
  val lutY0Vec   = Vec(FixedPointOps.pwlLog2Lut.take(16).map(v => U(v, 13 bits)))
  val lutDiffVec = Vec((0 until 16).map(i => U(FixedPointOps.pwlLog2Lut(i + 1) - FixedPointOps.pwlLog2Lut(i), 9 bits)))

  val eohFsm = new StateMachine {
    setEncoding(binaryOneHot)
    val sIdle       = new State with EntryPoint
    val sWrap1791a  = new State
    val sWrap1791b  = new State
    val sWrap0a     = new State
    val sWrap0b     = new State
    val sScanHistPipe  = new State
    val sScanHistDone1 = new State
    val sScanHistDone2 = new State
    val sMedDivWait    = new State
    val sMedShift      = new State
    val sMedEst        = new State
    val sMedScale1     = new State
    val sMedScale2a    = new State
    val sMedScale2b    = new State
    val sUpdateNf1a    = new State
    val sUpdateNf1a2   = new State
    val sUpdateNf1b    = new State
    val sUpdateNf1c    = new State
    val sUpdateNf1d    = new State
    val sUpdateNf2a    = new State
    val sUpdateNf2b1   = new State
    val sUpdateNf2b2   = new State
    val sUpdateNf2c1   = new State
    val sUpdateNf2c2   = new State
    val sUpdateNf2d    = new State
    val sUpdateNf2e    = new State
    val sUpdateNf3     = new State
    val sThreshMul     = new State
    val sCheckPeak     = new State
    val sCheckPeak1b   = new State
    val sCheckPeak1c   = new State
    val sCheckPeak1d   = new State
    val sCheckPeak2    = new State
    val sLog2Step1a    = new State
    val sLog2Step1b    = new State
    val sLog2Step2a    = new State
    val sLog2Step2b    = new State
    val sLog2Step2c    = new State
    val sParabWait     = new State
    val sParabLut      = new State
    val sParabMul      = new State
    val sParabDone1a   = new State
    val sParabDone1b   = new State
    val sParabDone2a   = new State
    val sParabDone2b   = new State
    val sStartDiv7     = new State
    val sFreqDiv       = new State
    val sFreqSign1     = new State
    val sFreqSign2     = new State
    val sEmit          = new State

    sIdle.whenIsActive {
      when(hopStreamDone) {
        goto(sWrap1791a)
      }
    }

    // Copy streaming peakBoot.best* into decoupled fsmBoot.finBest* & evaluate wraparound bin 1791
    sWrap1791a.whenIsActive {
      fsmBoot.finBestValid := peakBoot.bestValid
      fsmBoot.finBestK     := peakBoot.bestK
      fsmBoot.finBestPm    := peakBoot.bestPm
      fsmBoot.finBestP0    := peakBoot.bestP0
      fsmBoot.finBestPp    := peakBoot.bestPp
      fsmBoot.wrap1791Win  := peakBoot.m1791 && (!peakBoot.bestValid || (peakBoot.p1791 > peakBoot.bestP0))
      goto(sWrap1791b)
    }

    sWrap1791b.whenIsActive {
      when(fsmBoot.wrap1791Win) {
        fsmBoot.finBestValid := True
        fsmBoot.finBestK     := U(1791, 11 bits)
        fsmBoot.finBestPm    := peakBoot.pPrev2
        fsmBoot.finBestP0    := peakBoot.p1791
        fsmBoot.finBestPp    := peakBoot.pBin0
      }
      goto(sWrap0a)
    }

    // Finish circular wraparound evaluation for bin 0 (>= preserves np.argmax smallest-index tie-break)
    sWrap0a.whenIsActive {
      fsmBoot.wrap0Win := peakBoot.mBin0 && (!fsmBoot.finBestValid || (peakBoot.pBin0 >= fsmBoot.finBestP0))
      goto(sWrap0b)
    }

    sWrap0b.whenIsActive {
      when(fsmBoot.wrap0Win) {
        fsmBoot.finBestValid := True
        fsmBoot.finBestK     := U(0, 11 bits)
        fsmBoot.finBestPm    := peakBoot.p1791
        fsmBoot.finBestP0    := peakBoot.pBin0
        fsmBoot.finBestPp    := peakBoot.pBin1
      }
      fsmBoot.scanIdx          := 0
      fsmBoot.scanEnA          := False
      fsmBoot.scanEnB          := False
      fsmBoot.scanEnC          := False
      spurPipeBoot.histRdAddrR := 0
      histScanMode             := True
      fsmBoot.scanCum          := 0
      fsmBoot.scanCumPrev      := 0
      fsmBoot.scanCntReg       := 0
      fsmBoot.scanCntPrev      := 0
      fsmBoot.medFound         := False
      fsmBoot.medBucket        := 0
      fsmBoot.medCumBef        := 0
      fsmBoot.medCntB          := 1
      goto(sScanHistPipe)
    }

    // 3-stage pipelined scan+clear of 74 histogram bins (1 carry chain/cycle, direct 1-bit FF enables!)
    sScanHistPipe.whenIsActive {
      val idx = fsmBoot.scanIdx // 0..76
      fsmBoot.scanEnA := (idx < U(74, 7 bits))
      fsmBoot.scanEnB := fsmBoot.scanEnA
      fsmBoot.scanEnC := fsmBoot.scanEnB

      when(fsmBoot.scanEnA) {
        fsmBoot.scanCntReg := histRdSync
        histClearEn        := True
        histClearAddr      := (idx - U(1, 7 bits))
      }
      when(fsmBoot.scanEnB) {
        fsmBoot.scanCumPrev := fsmBoot.scanCum
        fsmBoot.scanCntPrev := fsmBoot.scanCntReg
        fsmBoot.scanCum     := fsmBoot.scanCum + fsmBoot.scanCntReg
      }
      when(fsmBoot.scanEnC) {
        val bucketIdx = (idx - U(3, 7 bits))
        val target    = histArea.cfarCount(histArea.cfarCount.getWidth - 1 downto 1)
        when(!fsmBoot.medFound && (fsmBoot.scanCum > target)) {
          fsmBoot.medFound  := True
          fsmBoot.medBucket := bucketIdx
          fsmBoot.medCumBef := fsmBoot.scanCumPrev
          // scanCumPrev <= target and scanCumPrev + scanCntPrev > target strictly implies scanCntPrev >= 1
          fsmBoot.medCntB   := fsmBoot.scanCntPrev
        }
      }
      when(idx === U(76, 7 bits)) {
        histScanMode := False
        goto(sScanHistDone1)
      } otherwise {
        val nextIdx = idx + 1
        fsmBoot.scanIdx          := nextIdx
        spurPipeBoot.histRdAddrR := nextIdx
      }
    }

    // Split medSkip/medNum/burstActive/nfInitCond registration from medDiv.start (cuts 8.66 ns medDiv.LSR!)
    sScanHistDone1.whenIsActive {
      val target = histArea.cfarCount(histArea.cfarCount.getWidth - 1 downto 1)
      fsmBoot.medSkipR     := !fsmBoot.medFound || (fsmBoot.medBucket === 0) || (histArea.cfarCount === 0)
      fsmBoot.medNumR      := (target - fsmBoot.medCumBef).resize(16 bits)
      fsmBoot.burstActiveR := nfNonZeroReg && (fsmBoot.finBestP0 > threshBoot.preThreshU36)
      fsmBoot.nfInitCondR  := !hopGe1Reg || !nfNonZeroReg
      goto(sScanHistDone2)
    }

    sScanHistDone2.whenIsActive {
      when(fsmBoot.medSkipR) {
        fsmBoot.instNoise := U(1, 36 bits)
        goto(sUpdateNf1a)
      } otherwise {
        medDiv.io.start := True
        medDiv.io.num   := fsmBoot.medNumR
        medDiv.io.den   := fsmBoot.medCntB.resize(16 bits)
        goto(sMedDivWait)
      }
    }

    // Reconstruct half-octave median (3-stage: capture quot+shiftAmt -> barrel shift -> 36b add; cuts 11.92 ns!)
    sMedDivWait.whenIsActive {
      when(medDiv.io.done) {
        val bMinus1 = (fsmBoot.medBucket - U(1, 7 bits))
        val msbIdx  = bMinus1(6 downto 1) // 0..35
        fsmBoot.medQuotReg    := medDiv.io.quot
        fsmBoot.medMsbIdxReg  := msbIdx
        fsmBoot.medIsUpperReg := bMinus1(0)
        when(msbIdx <= U(1, 6 bits)) {
          fsmBoot.medShModeReg := U(0, 2 bits)
          fsmBoot.medShAmtReg  := U(0, 5 bits)
        } elsewhen (msbIdx < U(16, 6 bits)) {
          fsmBoot.medShModeReg := U(1, 2 bits)
          fsmBoot.medShAmtReg  := (U(16, 6 bits) - msbIdx)(4 downto 0)
        } otherwise {
          fsmBoot.medShModeReg := U(2, 2 bits)
          fsmBoot.medShAmtReg  := (msbIdx - U(16, 6 bits))(4 downto 0)
        }
        goto(sMedShift)
      }
    }

    sMedShift.whenIsActive {
      val base  = (U(1, 36 bits) |<< fsmBoot.medMsbIdxReg)
      val halfB = base(base.getWidth - 1 downto 1).resize(36 bits)
      fsmBoot.medLoVal := Mux(fsmBoot.medIsUpperReg, base + halfB, base)
      switch(fsmBoot.medShModeReg) {
        is(U(0, 2 bits)) {
          fsmBoot.medFracPart := fsmBoot.medQuotReg(14).asUInt.resize(36 bits)
        }
        is(U(1, 2 bits)) {
          fsmBoot.medFracPart := (fsmBoot.medQuotReg.resize(36 bits) >> fsmBoot.medShAmtReg)
        }
        default {
          fsmBoot.medFracPart := (fsmBoot.medQuotReg.resize(36 bits) |<< fsmBoot.medShAmtReg)
        }
      }
      goto(sMedEst)
    }

    sMedEst.whenIsActive {
      fsmBoot.medEstReg := (fsmBoot.medLoVal + fsmBoot.medFracPart).resize(36 bits)
      goto(sMedScale1)
    }

    sMedScale1.whenIsActive {
      // 181 = (128 + 32 + 16) + (4 + 1) + 64 rounding bias (2-stage 0-DSP adder tree)
      val medExt = fsmBoot.medEstReg.resize(44 bits)
      fsmBoot.med181A := (medExt |<< 7) + (medExt |<< 5) + (medExt |<< 4)
      fsmBoot.med181B := (medExt |<< 2) + medExt + U(64, 44 bits)
      goto(sMedScale2a)
    }

    // Split 44b add from 36b zero-detect clamp (cuts 9.30 ns instNoise.LSR!)
    sMedScale2a.whenIsActive {
      fsmBoot.med181SumR := fsmBoot.med181A + fsmBoot.med181B
      goto(sMedScale2b)
    }

    sMedScale2b.whenIsActive {
      val meanU = fsmBoot.med181SumR(43 downto 7).resize(36 bits)
      fsmBoot.instNoise := Mux(meanU === 0, U(1, 36 bits), meanU)
      goto(sUpdateNf1a)
    }

    // Burst-gated fractional leaky OS-CFAR noise floor update (uses pre-registered burstActiveR/nfInitCondR!)
    sUpdateNf1a.whenIsActive {
      val shift = Mux(io.csr.osCfarAlphaShift > U(12, 4 bits), U(12, 4 bits), io.csr.osCfarAlphaShift)
      fsmBoot.nfShiftCand := shift

      when(fsmBoot.nfInitCondR) {
        fsmBoot.nfIsInit   := True
        fsmBoot.nfDoUpdate := True
        // 2-stage coarse (0/4/8/12) -> fine (0..3) left shift (cuts 7.88 ns nfInitShiftR!)
        val inst48 = fsmBoot.instNoise.resize(48 bits)
        fsmBoot.nfInitCoarseR := shift(3 downto 2).mux(
          U(0, 2 bits) -> inst48,
          U(1, 2 bits) -> (inst48 |<< 4),
          U(2, 2 bits) -> (inst48 |<< 8),
          default      -> (inst48 |<< 12),
        )
        fsmBoot.nfHalfCand := U(0, 48 bits)
        goto(sUpdateNf1a2)
      } elsewhen (!fsmBoot.burstActiveR) {
        val twiceNf = Mux(noiseFloorReg(35), U((BigInt(1) << 36) - 1, 36 bits), (noiseFloorReg |<< 1))
        fsmBoot.nfClamped   := Mux(fsmBoot.instNoise < twiceNf, fsmBoot.instNoise, twiceNf)
        fsmBoot.nfFastShift := Mux((quietHops < U(32, 16 bits)) && (shift > U(3, 4 bits)), (shift - U(3, 4 bits)), U(0, 4 bits))
        fsmBoot.nfHalfCand  := Mux(shift === 0, U(0, 48 bits), (U(1, 48 bits) |<< (shift - 1)))
        fsmBoot.nfIsInit    := False
        fsmBoot.nfDoUpdate  := True
        goto(sUpdateNf1b)
      } otherwise {
        fsmBoot.nfIsInit   := False
        fsmBoot.nfDoUpdate := False
        goto(sUpdateNf2a)
      }
    }

    sUpdateNf1a2.whenIsActive {
      fsmBoot.nfInitShiftR := fsmBoot.nfShiftCand(1 downto 0).mux(
        U(0, 2 bits) -> fsmBoot.nfInitCoarseR,
        U(1, 2 bits) -> (fsmBoot.nfInitCoarseR |<< 1),
        U(2, 2 bits) -> (fsmBoot.nfInitCoarseR |<< 2),
        default      -> (fsmBoot.nfInitCoarseR |<< 3),
      )
      goto(sUpdateNf2a)
    }

    sUpdateNf1b.whenIsActive {
      fsmBoot.nfDiffS := fsmBoot.nfClamped.intoSInt - noiseFloorReg.intoSInt // 37b signed
      goto(sUpdateNf1c)
    }

    sUpdateNf1c.whenIsActive {
      fsmBoot.nfStepS := (fsmBoot.nfDiffS.resize(49 bits) |<< fsmBoot.nfFastShift)
      goto(sUpdateNf1d)
    }

    sUpdateNf1d.whenIsActive {
      // Dedicated 49b sum reg (separates 49b adder from 48b barrel-shift mux on nfAccCand!)
      fsmBoot.nfAccSumS := noiseFloorAcc.intoSInt + fsmBoot.nfStepS
      goto(sUpdateNf2a)
    }

    sUpdateNf2a.whenIsActive {
      val accU = Mux(fsmBoot.nfIsInit, fsmBoot.nfInitShiftR, Mux(fsmBoot.nfAccSumS < 0, U(0, 48 bits), fsmBoot.nfAccSumS.asUInt.resize(48 bits)))
      fsmBoot.nfAccCand   := accU
      fsmBoot.nfBiasedAcc := accU + fsmBoot.nfHalfCand
      goto(sUpdateNf2b1)
    }

    // Split 48b barrel shift from 36b zero-detect clamp on noiseFloorReg (cuts 9.23 ns 11-LUT path!)
    sUpdateNf2b1.whenIsActive {
      fsmBoot.nfShiftedR := (fsmBoot.nfBiasedAcc >> fsmBoot.nfShiftCand).resize(36 bits)
      goto(sUpdateNf2b2)
    }

    sUpdateNf2b2.whenIsActive {
      when(fsmBoot.nfDoUpdate) {
        nfNonZeroReg  := True // instNoise >= 1 and nfClip >= 1 always!
        noiseFloorAcc := fsmBoot.nfAccCand
        when(fsmBoot.nfIsInit) {
          noiseFloorReg := fsmBoot.instNoise
          quietHops     := U(1, 16 bits)
        } otherwise {
          noiseFloorReg := Mux(fsmBoot.nfShiftedR === 0, U(1, 36 bits), fsmBoot.nfShiftedR)
          when(quietHops < U(65535, 16 bits)) { quietHops := quietHops + 1 }
        }
      }
      goto(sUpdateNf2c1)
    }

    // 2-stage zero-adder 36-bit CLZ on noiseFloorReg + zero-CCU spurCapReg clamp (cuts 8.26 ns spurCapReg.LSR!)
    sUpdateNf2c1.whenIsActive {
      fsmBoot.nfClz1 := FixedPointOps.clz36Stage1(noiseFloorReg)
      goto(sUpdateNf2c2)
    }

    sUpdateNf2c2.whenIsActive {
      fsmBoot.nfLzReg := FixedPointOps.clz36Stage2(fsmBoot.nfClz1)
      // nfTimes4 < 16 <=> noiseFloorReg < 4 <=> !nfClz1.any(3:0).orR && !noiseFloorReg(3:2).orR (0 CCUs!)
      val nfLt4    = !fsmBoot.nfClz1.any(3 downto 0).orR && !noiseFloorReg(3 downto 2).orR
      val nfTimes4 = Mux(noiseFloorReg(35 downto 34).orR, U((BigInt(1) << 36) - 1, 36 bits), (noiseFloorReg |<< 2))
      threshBoot.spurCapReg := Mux(nfLt4, U(16, 36 bits), nfTimes4)
      goto(sUpdateNf2d)
    }

    // Precompute E6M12 exponent & subnormal flag, then 2-stage coarse/fine shift (cuts 7.90 ns seedCodeE6m12!)
    sUpdateNf2d.whenIsActive {
      fsmBoot.nfExpReg := (U(24, 6 bits) - fsmBoot.nfLzReg).resize(6 bits)
      fsmBoot.nfSubReg := (noiseFloorReg(35 downto 12) === 0)
      goto(sUpdateNf2e)
    }

    sUpdateNf2e.whenIsActive {
      val hi = fsmBoot.nfExpReg(4 downto 3)
      fsmBoot.nfCoarseShR := hi.mux(
        U(0, 2 bits) -> noiseFloorReg,
        U(1, 2 bits) -> noiseFloorReg(35 downto 8).resize(36 bits),
        U(2, 2 bits) -> noiseFloorReg(35 downto 16).resize(36 bits),
        default      -> noiseFloorReg(35 downto 24).resize(36 bits),
      )
      goto(sUpdateNf3)
    }

    sUpdateNf3.whenIsActive {
      when(!hopGe1Reg) {
        val fineMant = (fsmBoot.nfCoarseShR >> fsmBoot.nfExpReg(2 downto 0))(11 downto 0)
        threshBoot.seedCodeE6m12 := Mux(
          fsmBoot.nfSubReg,
          noiseFloorReg(17 downto 0),
          fsmBoot.nfExpReg @@ fineMant,
        )
      }
      // Start 16-cycle 0-DSP threshold multiplication using pre-registered bit-0 enables
      fsmBoot.mulBitIdx  := 0
      fsmBoot.mulSpurEnR := io.csr.spurMultQ8(0)
      fsmBoot.mulPreEnR  := io.csr.preMultQ8(0)
      fsmBoot.mulDetEnR  := io.csr.detMultQ8(0)
      fsmBoot.accSpur    := 0
      fsmBoot.accPre     := 0
      fsmBoot.accDet     := 0
      fsmBoot.mulNfShift := noiseFloorReg.resize(52 bits)
      goto(sThreshMul)
    }

    // 16-cycle 0-DSP shift-add multiplies (uses 1-bit FF enables; eliminates 16:1 CSR MUX on 156-bit CE!)
    sThreshMul.whenIsActive {
      when(fsmBoot.mulSpurEnR) { fsmBoot.accSpur := fsmBoot.accSpur + fsmBoot.mulNfShift }
      when(fsmBoot.mulPreEnR) { fsmBoot.accPre := fsmBoot.accPre + fsmBoot.mulNfShift }
      when(fsmBoot.mulDetEnR) { fsmBoot.accDet := fsmBoot.accDet + fsmBoot.mulNfShift }
      fsmBoot.mulNfShift := (fsmBoot.mulNfShift |<< 1)

      when(fsmBoot.mulBitIdx === U(15, 5 bits)) {
        goto(sCheckPeak)
      } otherwise {
        val nextBit = (fsmBoot.mulBitIdx + 1)(3 downto 0)
        fsmBoot.mulBitIdx  := fsmBoot.mulBitIdx + 1
        fsmBoot.mulSpurEnR := io.csr.spurMultQ8(nextBit)
        fsmBoot.mulPreEnR  := io.csr.preMultQ8(nextBit)
        fsmBoot.mulDetEnR  := io.csr.detMultQ8(nextBit)
      }
    }

    // Cycle 1: Latch thresholds, compute kDiffRaw & local time-max, shift 3-hop history
    sCheckPeak.whenIsActive {
      threshBoot.spurThreshX256 := fsmBoot.accSpur
      val newPreThresh = fsmBoot.accPre(fsmBoot.accPre.getWidth - 1 downto 8).resize(36 bits)
      val newDetThresh = fsmBoot.accDet(fsmBoot.accDet.getWidth - 1 downto 8).resize(36 bits)
      threshBoot.preThreshU36 := newPreThresh
      threshBoot.detThreshU36 := newDetThresh

      fsmBoot.kDiffRawReg := (fsmBoot.finBestK.intoSInt - hist3Boot.persistLastBin.intoSInt).abs

      // Shift 3-hop history: h0=prev2, h1=cand, h2=curr (persist filled in sCheckPeak1b)
      val newCurr = HopSummary()
      newCurr.winStart := peakBoot.hopWinSt
      newCurr.kMax     := fsmBoot.finBestK
      newCurr.pM       := fsmBoot.finBestPm
      newCurr.p0       := fsmBoot.finBestP0
      newCurr.pP       := fsmBoot.finBestPp
      newCurr.noise    := noiseFloorReg
      newCurr.persist  := U(0, 8 bits)

      val prev2 = hist3Boot.h1
      val cand  = hist3Boot.h2

      hist3Boot.h0 := hist3Boot.h1
      hist3Boot.h1 := hist3Boot.h2
      hist3Boot.h2 := newCurr

      hopCount := hopCount + 1
      when(histCount < U(3, 2 bits)) { histCount := histCount + 1 }

      // threshBoot.detThreshU36 holds cand's exact detThresh before this edge commits newDetThresh
      val candDetThresh = threshBoot.detThreshU36
      fsmBoot.candCmpDet  := (histCount >= U(2, 2 bits)) && (cand.p0 > candDetThresh)
      fsmBoot.candCmpPrev := (cand.p0 >= prev2.p0)
      fsmBoot.candCmpNext := (cand.p0 > newCurr.p0)
      fsmBoot.candCmpWin  := (cand.winStart >= U(128, 48 bits))
      // Register signed kMax diff here; range-check [-2..+2] in sCheckPeak1b (cuts 10.12 ns 3-carry candNearReg!)
      fsmBoot.candKDiffS  := newCurr.kMax.intoSInt - cand.kMax.intoSInt
      goto(sCheckPeak1b)
    }

    // Cycle 1b: Pre-register 36b preThresh compare, wrapped nearPrev, candNearReg & localMax (cuts 8.45 ns h2.persist!)
    sCheckPeak1b.whenIsActive {
      fsmBoot.candLocalMax  := fsmBoot.candCmpDet && fsmBoot.candCmpPrev && fsmBoot.candCmpNext && fsmBoot.candCmpWin
      fsmBoot.candNearReg   := (fsmBoot.candKDiffS >= S(-2, 12 bits)) && (fsmBoot.candKDiffS <= S(2, 12 bits))
      fsmBoot.bestGtPreR    := (fsmBoot.finBestP0 > threshBoot.preThreshU36)
      fsmBoot.nearPrevR     := (fsmBoot.kDiffRawReg <= U(2, 12 bits)) || (fsmBoot.kDiffRawReg >= U(1790, 12 bits))
      fsmBoot.lastBinValidR := (hist3Boot.persistLastBin < U(1792, 11 bits))
      goto(sCheckPeak1c)
    }

    // Cycle 1c: Commit persistRun & h2.persist cleanly from registered 1-bit flags
    sCheckPeak1c.whenIsActive {
      val nextPersist = UInt(8 bits)
      when(fsmBoot.bestGtPreR) {
        when(fsmBoot.lastBinValidR && fsmBoot.nearPrevR) {
          nextPersist := Mux(hist3Boot.persistRun === U(255, 8 bits), U(255, 8 bits), hist3Boot.persistRun + 1)
        } otherwise {
          nextPersist := U(1, 8 bits)
        }
        hist3Boot.persistLastBin := fsmBoot.finBestK
      } otherwise {
        nextPersist              := U(0, 8 bits)
        hist3Boot.persistLastBin := U(2047, 11 bits)
      }
      hist3Boot.persistRun := nextPersist
      hist3Boot.h2.persist := nextPersist
      goto(sCheckPeak1d)
    }

    // Cycle 1d: Parallel 8b persist compares
    sCheckPeak1d.whenIsActive {
      val minP       = io.csr.minPersistHops.resize(8 bits)
      val candOk     = (hist3Boot.h1.persist >= minP)
      val currOk     = fsmBoot.candNearReg && (hist3Boot.h2.persist >= minP)
      val persistOk  = (io.csr.minPersistHops <= U(1, 4 bits)) || candOk || currOk
      fsmBoot.candAccept := fsmBoot.candLocalMax && persistOk
      goto(sCheckPeak2)
    }

    // Cycle 2: Branch on registered candAccept & compute parabolic num/den + CLZ on hist3Boot.h1
    sCheckPeak2.whenIsActive {
      when(fsmBoot.candAccept) {
        val cand = hist3Boot.h1
        val numS = cand.pM.intoSInt - cand.pP.intoSInt // 37b signed
        val denS = ((cand.pM.resize(38 bits).intoSInt - (cand.p0.resize(38 bits).intoSInt |<< 1) + cand.pP.resize(38 bits).intoSInt) |<< 1)
        fsmBoot.candNoise   := cand.noise
        fsmBoot.candNoiseLz := FixedPointOps.clzUInt(cand.noise)
        fsmBoot.parabNumS   := numS
        fsmBoot.parabDenS   := denS
        goto(sLog2Step1a)
      } otherwise {
        goto(sIdle)
      }
    }

    // Split 36b barrel shift from 16-entry log2 LUT lookup (cuts 9.00 ns 10-LUT log2Diff!)
    sLog2Step1a.whenIsActive {
      val u  = fsmBoot.candNoise
      val lz = fsmBoot.candNoiseLz
      fsmBoot.log2IsZero  := (u === 0)
      fsmBoot.log2K       := (U(35, 6 bits) - lz).resize(8 bits)
      fsmBoot.log2NormReg := (u |<< lz).resize(36 bits)
      fsmBoot.parabNegNum := fsmBoot.parabNumS < 0
      fsmBoot.parabAbsNum := fsmBoot.parabNumS.abs.resize(37 bits)
      fsmBoot.parabAbsDen := (-fsmBoot.parabDenS).asUInt.resize(37 bits)
      goto(sLog2Step1b)
    }

    sLog2Step1b.whenIsActive {
      val frac12 = fsmBoot.log2NormReg(34 downto 23)
      val seg    = frac12(11 downto 8)
      fsmBoot.log2Y0   := lutY0Vec(seg)
      fsmBoot.log2Diff := lutDiffVec(seg)
      fsmBoot.log2Sub  := frac12(7 downto 0)
      goto(sLog2Step2a)
    }

    // 3-cycle 0-DSP pipelined PWL log2 (fold +128 into log2MulLo to eliminate 2nd adder on log2Frac12!)
    sLog2Step2a.whenIsActive {
      val a9    = fsmBoot.log2Diff
      val b8    = fsmBoot.log2Sub
      val terms = (0 until 8).map(bit => Mux(b8(bit), a9.resize(17 bits) |<< bit, U(0, 17 bits)))
      fsmBoot.log2MulLo := (terms(0) + terms(1)) + (terms(2) + terms(3)) + U(128, 17 bits)
      fsmBoot.log2MulHi := (terms(4) + terms(5)) + (terms(6) + terms(7))
      goto(sLog2Step2b)
    }

    sLog2Step2b.whenIsActive {
      val interpSum = fsmBoot.log2MulLo + fsmBoot.log2MulHi
      val interp    = interpSum(16 downto 8)
      fsmBoot.log2Frac12 := (fsmBoot.log2Y0 + interp.resize(13 bits)).resize(14 bits)
      goto(sLog2Step2c)
    }

    sLog2Step2c.whenIsActive {
      val fracQ08 = FixedPointOps.roundConvergentShift(fsmBoot.log2Frac12.intoSInt, 4)
      val log2Val = ((fsmBoot.log2K.intoSInt.resize(16 bits) |<< 8) + fracQ08.resize(16 bits)).resize(16 bits)
      fsmBoot.log2NfQ8_8 := Mux(fsmBoot.log2IsZero, S(-32767, 16 bits), log2Val)
      when(fsmBoot.parabDenS >= 0) {
        val candK         = hist3Boot.h1.kMax
        val candSignedBin = Mux(candK >= U(896, 11 bits), (candK.intoSInt - S(1792, 12 bits)).resize(12 bits), candK.intoSInt.resize(12 bits))
        // Reuse sParabDone2b for .abs (eliminates 2nd serial carry & 2nd writer MUX on div7Num; cuts 8.10 ns!)
        fsmBoot.parabNumQ15 := (candSignedBin.resize(27 bits) |<< 15)
        goto(sParabDone2b)
      } otherwise {
        parabDiv.io.start := True
        parabDiv.io.num   := fsmBoot.parabAbsNum
        parabDiv.io.den   := fsmBoot.parabAbsDen
        goto(sParabWait)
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
      val idx   = raw(raw.getWidth - 1 downto 9).resize(6 bits) // 0..32
      val frac  = raw(8 downto 0) // 0..511
      val idxCl = Mux(idx >= U(32, 6 bits), U(31, 6 bits), idx)
      val diff  = biasDiffLutVec(idxCl(4 downto 0))
      fsmBoot.parabIdxGe32  := (idx >= U(32, 6 bits))
      fsmBoot.parabY0       := biasLutVec(idxCl.resize(6 bits))
      fsmBoot.parabMulDiff  := diff
      fsmBoot.parabMulShift := diff.resize(20 bits)
      fsmBoot.parabMulFrac  := frac
      fsmBoot.parabMulIdx   := 0
      fsmBoot.parabMulAcc   := 0
      goto(sParabMul)
    }

    // 9-cycle 0-DSP shift-add multiply using shifting multiplicand (eliminates variable shifter; cuts 8.24 ns!)
    sParabMul.whenIsActive {
      val bIdx = fsmBoot.parabMulIdx
      when(fsmBoot.parabMulFrac(bIdx)) {
        fsmBoot.parabMulAcc := fsmBoot.parabMulAcc + fsmBoot.parabMulShift
      }
      fsmBoot.parabMulShift := (fsmBoot.parabMulShift |<< 1)
      when(bIdx === U(8, 4 bits)) {
        goto(sParabDone1a)
      } otherwise {
        fsmBoot.parabMulIdx := bIdx + 1
      }
    }

    // Split 3 serial carries (+256 -> +y0 -> negate) across 2 cycles (cuts 9.68 ns parabDQ15Reg!)
    sParabDone1a.whenIsActive {
      val prodSum = fsmBoot.parabMulAcc + U(256, 20 bits)
      fsmBoot.parabCorrU := Mux(fsmBoot.parabIdxGe32, biasLutVec(U(32, 6 bits)), fsmBoot.parabY0 + prodSum(19 downto 9).resize(16 bits))
      goto(sParabDone1b)
    }

    sParabDone1b.whenIsActive {
      fsmBoot.parabDQ15Reg := Mux(fsmBoot.parabNegNum, fsmBoot.parabCorrU.asSInt, -fsmBoot.parabCorrU.asSInt)
      goto(sParabDone2a)
    }

    sParabDone2a.whenIsActive {
      val candK   = hist3Boot.h1.kMax
      val signedB = Mux(candK >= U(896, 11 bits), (candK.intoSInt - S(1792, 12 bits)).resize(12 bits), candK.intoSInt.resize(12 bits))
      fsmBoot.parabNumQ15 := (signedB.resize(27 bits) |<< 15) + fsmBoot.parabDQ15Reg.resize(27 bits)
      goto(sParabDone2b)
    }

    sParabDone2b.whenIsActive {
      fsmBoot.freqNeg := fsmBoot.parabNumQ15 < 0
      fsmBoot.div7Num := fsmBoot.parabNumQ15.abs.resize(26 bits)
      goto(sStartDiv7)
    }

    sStartDiv7.whenIsActive {
      div7.io.start := True
      div7.io.num   := fsmBoot.div7Num
      div7.io.den   := U(7, 3 bits)
      goto(sFreqDiv)
    }

    sFreqDiv.whenIsActive {
      when(div7.io.done) {
        // Exact round((num_q15 * 256) / 7) = (quot << 8) + round(rem * 256 / 7)
        val remTable = Vec(Seq(0, 37, 73, 110, 146, 183, 219, 0).map(v => U(v, 9 bits)))
        fsmBoot.freqMagQ31 := ((div7.io.quot.resize(34 bits) |<< 8) + remTable(div7.io.rem).resize(34 bits))
        goto(sFreqSign1)
      }
    }

    // Split 34b sign negate from 32b symmetric saturation (cuts 8.74 ns trigPayload_freqNormQ1!)
    sFreqSign1.whenIsActive {
      fsmBoot.freqSignedR                := Mux(fsmBoot.freqNeg, -fsmBoot.freqMagQ31.intoSInt, fsmBoot.freqMagQ31.intoSInt)
      fsmBoot.trigPayload.startSampleCnt := (hist3Boot.h1.winStart - U(128, 48 bits))
      fsmBoot.trigPayload.log2NfQ8_8     := fsmBoot.log2NfQ8_8
      fsmBoot.trigPayload.peakPowerU36   := hist3Boot.h1.p0
      fsmBoot.trigPayload.noiseFloorU36  := hist3Boot.h1.noise
      goto(sFreqSign2)
    }

    sFreqSign2.whenIsActive {
      val freqOut = FixedPointOps.satSigned(fsmBoot.freqSignedR, 32)
      fsmBoot.freqQ1_31                 := freqOut
      fsmBoot.trigPayload.freqNormQ1_31 := freqOut
      goto(sEmit)
    }

    sEmit.whenIsActive {
      trigValidReg := True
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
    nfNonZeroReg  := False
    noiseFloorAcc := 0
    histCount     := 0
  }
}
