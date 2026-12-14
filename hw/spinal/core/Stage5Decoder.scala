package adsb.core

import adsb.dsp._
import spinal.core._
import spinal.lib._
import spinal.lib.fsm._

/** Validated decoded DF17/DF18 frame passed from Stage 5 to Stage 6a. */
case class Stage5Candidate() extends Bundle {
  val payload112    = Bits(112 bits)
  val df            = UInt(5 bits)
  val errBits       = UInt(2 bits)
  val icaoHit       = Bool()
  val shiftAmbig    = Bool()
  val toaUq48_16    = UInt(64 bits)
  val freqNormQ1_31 = SInt(32 bits)
  val cn0DbHzQ8_8   = SInt(16 bits)
}

/** Stage 5: Overlapped Incremental Sliding CRC-24, Selectable CrcCorrector, Soft Gate,
  * 2-Way Set-Associative ICAO Cache, Coherent Correlation, Parabolic TOA & PWL C/N0.
  *
  * Matches sim/golden_model/stage5_decoder.py with 0 DSPs:
  * - Overlapped 8-phase 1-bit sliding CRC-24 during Stage 4 Pass 2 (tau in [1..256]).
  * - Plug-in `CrcCorrector` trait (default: 6-BRAM36 `Cuckoo2SlotCorrector`).
  * - `m_mem` (`SdpBram(21, 2048)` = 1.5 BRAM36 / 3 EBR18) stores Pass-2 Manchester outputs.
  * - `icaoCacheMem` (`SdpBram(36, 512)` = 0.5 BRAM36 / 1 EBR18) implements 1,024-entry 2-way cache.
  * - Zero async resets; datapath/working regs use BOOT initial values.
  */
class Stage5Decoder(
    val cfg: AdsbRxConfig,
    correctorFactory: AdsbRxConfig => CrcCorrector = c => new Cuckoo2SlotCorrector(c),
) extends Component {
  val io = new Bundle {
    val csr         = in(AdsbCsrConfig())
    val jobStart    = in Bool ()
    val jobAbort    = in Bool ()
    val jobDispatch = in(Stage3Dispatch())
    val mfValid     = in Bool ()
    val mfIdx       = in UInt (11 bits) // 0..1152
    val mfM         = in SInt (21 bits)
    val mfLlr       = in UInt (16 bits)
    val mfSdc       = in SInt (28 bits)
    val pass2Done   = in Bool ()

    val busy        = out Bool ()
    val candOut     = master Flow (Stage5Candidate())
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // =========================================================================
  // 1. Submodules: CrcCorrector, m_mem (2048x21), ICAO 2-way cache (512x36), TOA Div
  // =========================================================================
  val corrector    = correctorFactory(cfg)
  val mMem         = new SdpBram(SInt(21 bits), 2048)
  val icaoCacheMem = new SdpBram(Bits(36 bits), cfg.icaoCacheSets)
  val toaDiv       = new FractionalRestoringDiv(31, 16)

  val icaoSetW = log2Up(cfg.icaoCacheSets) // 9 for 512 sets
  val icaoTagW = 24 - icaoSetW             // 15 bits

  // Combinational 1-bit Mode-S CRC-24 LFSR step
  def crc24Step(state: Bits, bitIn: Bool): Bits = {
    val msb = state(23)
    val nxt = (state(22 downto 0) ## bitIn)
    Mux(msb, nxt ^ B(RomGenerator.ModesCrcPoly, 24 bits), nxt)
  }

  // Combinational DF17/DF18 structural validator (matches is_valid_df17_df18_structure)
  def isValidDf17Df18(p: Bits): (Bool, UInt, Bits) = {
    val df   = p(111 downto 107).asUInt
    val caCf = p(106 downto 104).asUInt
    val icao = p(103 downto 80)
    val me   = p(79 downto 24)
    val tc   = p(79 downto 75).asUInt

    val dfOk   = (df === U(17, 5 bits)) || (df === U(18, 5 bits))
    val cfOk   = (df === U(17, 5 bits)) || (caCf === U(0, 3 bits)) || (caCf === U(1, 3 bits)) ||
      (caCf === U(2, 3 bits)) || (caCf === U(5, 3 bits)) || (caCf === U(6, 3 bits))
    val icaoOk = (icao =/= B(0x000000, 24 bits)) && (icao =/= B(0xffffff, 24 bits))
    val meOk   = me.orR
    val tcOk   = ((tc >= U(1, 5 bits)) && (tc <= U(22, 5 bits))) ||
      (tc === U(28, 5 bits)) || (tc === U(29, 5 bits)) || (tc === U(31, 5 bits))

    (dfOk && cfOk && icaoOk && meOk && tcOk, df, icao)
  }

  def flipBit112(p: Bits, pos: UInt): Bits = {
    // pos 0 = bit 111 (MSB), pos 111 = bit 0 (LSB)
    val bitIdx = (U(111, 7 bits) - pos)
    p ^ (B(1, 112 bits) |<< bitIdx)
  }

  // =========================================================================
  // 2. Overlapped Streaming Front-End (during Stage 4 Pass 2)
  // =========================================================================
  // Delay stream by 6 cycles (1 reg mMem rdAddr + 2 mMem BRAM + 1 abs + 1 sat + 1 phase pre-read)
  val sValD1 = RegInit(False)
  val sValD2 = RegInit(False)
  val sValD3 = RegInit(False)
  val sValD4 = RegInit(False)
  val sValD5 = RegInit(False)
  val sValD6 = RegInit(False)
  // Register clearAll locally inside Stage 5 to isolate cross-chip Stage 3 jobAbort routing (cuts 8.37/8.13 ns!)
  val clearAll = RegNext(io.csr.softReset || io.jobAbort, init = False)

  when(clearAll || io.jobStart) {
    sValD1 := False; sValD2 := False; sValD3 := False; sValD4 := False; sValD5 := False; sValD6 := False
  } otherwise {
    sValD1 := io.mfValid; sValD2 := sValD1; sValD3 := sValD2; sValD4 := sValD3; sValD5 := sValD4; sValD6 := sValD5
  }

  val stBoot = new ClockingArea(bootCd) {
    val jobDisp = Reg(Stage3Dispatch())
    jobDisp.startSampleCnt init 0; jobDisp.freqNormQ1_31 init 0; jobDisp.log2NfQ8_8 init 0

    val idxD1  = RegNext(io.mfIdx, init = U(0, 11 bits))
    val idxD2  = RegNext(idxD1, init = U(0, 11 bits))
    val idxD3  = RegNext(idxD2, init = U(0, 11 bits))
    val idxD4  = RegNext(idxD3, init = U(0, 11 bits))
    val idxD5  = RegNext(idxD4, init = U(0, 11 bits))
    val idxD6  = RegNext(idxD5, init = U(0, 11 bits))
    val bitD1  = RegNext(!io.mfM.msb, init = False) // hard_bit = (m >= 0)
    val bitD2  = RegNext(bitD1, init = False)
    val bitD3  = RegNext(bitD2, init = False)
    val bitD4  = RegNext(bitD3, init = False)
    val bitD5  = RegNext(bitD4, init = False)
    val bitD6  = RegNext(bitD5, init = False)
    val llrD1  = RegNext(io.mfLlr, init = U(0, 16 bits))
    val llrD2  = RegNext(llrD1, init = U(0, 16 bits))
    val llrD3  = RegNext(llrD2, init = U(0, 16 bits))
    val llrD4  = RegNext(llrD3, init = U(0, 16 bits))
    val llrD5  = RegNext(llrD4, init = U(0, 16 bits))
    val llrD6  = RegNext(llrD5, init = U(0, 16 bits))
    val sdcD1  = RegNext(io.mfSdc, init = S(0, 28 bits))
    val sdcD2  = RegNext(sdcD1, init = S(0, 28 bits))
    val sdcD3  = RegNext(sdcD2, init = S(0, 28 bits))
    val sdcD4  = RegNext(sdcD3, init = S(0, 28 bits))
    val sdcD5  = RegNext(sdcD4, init = S(0, 28 bits))
    val sdcD6  = RegNext(sdcD5, init = S(0, 28 bits))
    val mRdAbsD4    = RegInit(U(0, 21 bits))
    val lOutD5      = RegInit(U(0, 16 bits))
    val lDiffD6     = RegInit(S(0, 17 bits))
    // Pre-read distributed phaseStateMem & bitCnt at Cycle 5 (idxD5) -> zero RAW hazard (8 cycles between same ph!)
    val phaseWordD6 = RegInit(B(0, 159 bits))
    val cntCurD6    = RegInit(U(0, 7 bits))
    val cntIsZeroD6 = RegInit(True)
    val cntIsFullD6 = RegInit(False)
    val inEvalD6    = RegInit(False)

    // 8-phase bit counts + 1-bit zero/full flags (eliminates 7-bit zero-detect after 8:1 MUX; cuts 8.50 ns!)
    val bitCnt       = Vec(RegInit(U(0, 7 bits)), 8)
    val bitCntIsZero = Vec(RegInit(True), 8)
    val bitCntIsFull = Vec(RegInit(False), 8)

    // Pipeline registers aligning 1-cycle syndrome reg + 5-cycle CrcCorrector + 3-cycle flip1/flip2/mux split
    val cSynIn    = RegInit(B(0, 24 bits))
    val cTauPipe  = Vec(RegInit(U(0, 9 bits)), 6)
    val cSrPipe   = Vec(RegInit(B(0, 112 bits)), 6)
    val cSynZPipe = Vec(RegInit(False), 6)
    val cSumPipe  = Vec(RegInit(U(0, 23 bits)), 6)
    val cSdcPipe  = Vec(RegInit(S(0, 28 bits)), 6)

    val cFlip1D4   = RegInit(B(0, 112 bits))
    val cSrD4      = RegInit(B(0, 112 bits))
    val cSynZD4    = RegInit(False)
    val cHitD4     = RegInit(False)
    val cPos1D4    = RegInit(U(0, 7 bits))
    val cPos2D4    = RegInit(U(0, 7 bits))
    val cTauD4     = RegInit(U(0, 9 bits))
    val cSumLlrD4  = RegInit(U(0, 23 bits))
    val cSdcD4     = RegInit(S(0, 28 bits))

    val cFlip2D5   = RegInit(B(0, 112 bits))
    val cFlip1D5   = RegInit(B(0, 112 bits))
    val cSrD5      = RegInit(B(0, 112 bits))
    val cSynZD5    = RegInit(False)
    val c1BitD5    = RegInit(False)
    val c2BitD5    = RegInit(False)
    val cPos1D5    = RegInit(U(0, 7 bits))
    val cPos2D5    = RegInit(U(0, 7 bits))
    val cTauD5     = RegInit(U(0, 9 bits))
    val cSumLlrD5  = RegInit(U(0, 23 bits))
    val cSdcD5     = RegInit(S(0, 28 bits))

    val cTauD6     = RegInit(U(0, 9 bits))
    val cSumLlrD6  = RegInit(U(0, 23 bits))
    val cSdcD6     = RegInit(S(0, 28 bits))
    val cCandOkD6  = RegInit(False)
    val cErrD6     = RegInit(U(0, 2 bits))
    val cPayD6     = RegInit(B(0, 112 bits))
    val cPos1D6    = RegInit(U(0, 7 bits))
    val cPos2D6    = RegInit(U(0, 7 bits))
  }

  // 8-phase sliding state (sr112[112] ## lfsr[24] ## sumLlr[23] = 159b x 8) in distributed LUT-RAM
  val phaseStateMem = Mem(Bits(159 bits), 8)
  phaseStateMem.addAttribute("ram_style", "distributed")
  phaseStateMem.addAttribute("ramstyle", "MLAB")

  // Candidate Queue (16 entries x 217b) in distributed LUT-RAM (eliminates 3,472-FF 16-way crossbar)
  case class QueuedCand() extends Bundle {
    val tau        = UInt(9 bits)
    val payload112 = Bits(112 bits)
    val errBits    = UInt(2 bits)
    val pos1       = UInt(7 bits)
    val pos2       = UInt(7 bits)
    val sumLlr     = UInt(23 bits)
    val sdc        = SInt(28 bits)
    val df         = UInt(5 bits)
    val icao       = Bits(24 bits)
  }

  val candQueueCount = RegInit(U(0, 5 bits)) // 0..16
  val candQueueMem   = Mem(QueuedCand(), 16)
  candQueueMem.addAttribute("ram_style", "distributed")
  candQueueMem.addAttribute("ramstyle", "MLAB")

  // Registered write port directly in front of 217-bit candQueueMem (cuts 9.97 ns DPRAM.WD path!)
  val candWrEnD6 = RegInit(False)
  val candWrBoot = new ClockingArea(bootCd) {
    val wrData = Reg(QueuedCand())
    wrData.tau init 0; wrData.payload112 init 0; wrData.errBits init 0; wrData.pos1 init 0; wrData.pos2 init 0
    wrData.sumLlr init 0; wrData.sdc init 0; wrData.df init 0; wrData.icao init 0
  }
  val candDoWr = candWrEnD6 && !clearAll && !io.jobStart && (candQueueCount < U(16, 5 bits))
  candQueueMem.write(address = candQueueCount(3 downto 0), data = candWrBoot.wrData, enable = candDoWr)

  // Valid pipeline for 1-cycle syn reg + 5-cycle CrcCorrector + 3-cycle flip1/flip2/mux split
  val corrValPipe = RegInit(U(0, 9 bits)) // bit 0=synReg, bit 5=corrOut(flip1), bit 6=flip2, bit 7=candMux, bit 8=structChk
  // Delay pass2Done by 17 cycles so all pipelined candidates finish pushing into candQueue
  val p2DonePipe = RegInit(U(0, 17 bits))

  when(clearAll || io.jobStart) {
    corrValPipe := 0
    p2DonePipe  := 0
  } otherwise {
    p2DonePipe := (p2DonePipe(15 downto 0) ## io.pass2Done).asUInt
  }

  // Cycle 3 -> 4 -> 5: Split |m_old| -> satUnsigned(>>4) (cuts 7.91 ns stBoot_lOutD3!)
  stBoot.mRdAbsD4 := mMem.io.rdData.abs
  stBoot.lOutD5   := FixedPointOps.satUnsigned(stBoot.mRdAbsD4(stBoot.mRdAbsD4.getWidth - 1 downto 4), 16)

  // Cycle 5 -> 6: Compute signed (lIn - lOut) & pre-read phaseStateMem + bitCnt/zero/full flags + eval range
  val phD5      = stBoot.idxD5(2 downto 0)
  stBoot.lDiffD6     := stBoot.llrD5.intoSInt - stBoot.lOutD5.intoSInt
  stBoot.phaseWordD6 := phaseStateMem.readAsync(phD5)
  stBoot.cntCurD6    := stBoot.bitCnt(phD5)
  stBoot.cntIsZeroD6 := stBoot.bitCntIsZero(phD5)
  stBoot.cntIsFullD6 := stBoot.bitCntIsFull(phD5)
  stBoot.inEvalD6    := sValD5 && (stBoot.idxD5 >= U(889, 11 bits)) && (stBoot.idxD5 <= U(1144, 11 bits))

  // Streaming CRC-24 & single-add LLR sum update (Cycle 6; uses registered phaseWordD6, cnt*D6, & lDiffD6)
  val ph         = stBoot.idxD6(2 downto 0)
  val phaseWord  = stBoot.phaseWordD6
  val srCur      = phaseWord(158 downto 47)
  val lfsrRaw    = phaseWord(46 downto 23)
  val sumRaw     = phaseWord(22 downto 0).asUInt
  val lfsrCur    = Mux(stBoot.cntIsZeroD6, B(0, 24 bits), lfsrRaw)
  val sumCur     = Mux(stBoot.cntIsZeroD6, U(0, 23 bits), sumRaw)
  val bIn        = stBoot.bitD6
  val lIn        = stBoot.llrD6

  val nextSr   = (srCur(110 downto 0) ## bIn)
  val stepLfsr = crc24Step(lfsrCur, bIn)
  val isFull   = stBoot.cntIsFullD6
  val bOut     = srCur(111)
  val nextLfsr = Mux(isFull && bOut, stepLfsr ^ B(RomGenerator.crc24C112, 24 bits), stepLfsr)
  val sumFull  = (sumCur.intoSInt + stBoot.lDiffD6.resize(24 bits)).asUInt(22 downto 0)
  val sumGrow  = (sumCur + lIn.resize(23 bits))
  val nextSum  = Mux(isFull, sumFull, sumGrow)

  // Direct registered write port -> phaseStateMem (8 cycles between same ph => 0 RAW hazard; cuts 10 paths 8.31 -> 2.5 ns!)
  val phaseWrEn = !io.jobStart && !clearAll && sValD6
  val phaseWrEnR = RegNext(phaseWrEn, init = False)
  val phaseWrBoot = new ClockingArea(bootCd) {
    val wrAddr = RegNext(ph, init = U(0, 3 bits))
    val wrData = RegNext(nextSr ## nextLfsr ## nextSum.asBits, init = B(0, 159 bits))
  }
  phaseStateMem.write(address = phaseWrBoot.wrAddr, data = phaseWrBoot.wrData, enable = phaseWrEnR)

  // Evaluate symmetric 256 alignments: tau = idxD6 - 888 in [1..256] (pre-registered inEvalD6 cuts 8.32 ns!)
  val inEvalRange = sValD6 && stBoot.inEvalD6
  val tauCur      = (stBoot.idxD6 - U(888, 11 bits)).resize(9 bits)

  // Registered inputs into 5-cycle CrcCorrector
  corrector.io.inValid  := corrValPipe(0)
  corrector.io.syndrome := stBoot.cSynIn

  when(io.jobStart) {
    stBoot.jobDisp := io.jobDispatch
    candQueueCount := 0
    for (p <- 0 until 8) {
      stBoot.bitCnt(p)       := U(0, 7 bits) // Only 72 FFs reset on jobStart
      stBoot.bitCntIsZero(p) := True
      stBoot.bitCntIsFull(p) := False
    }
  } elsewhen (clearAll) {
    candQueueCount := 0
  } otherwise {
    when(sValD6 && !isFull) {
      stBoot.bitCnt(ph)       := stBoot.cntCurD6 + 1
      stBoot.bitCntIsZero(ph) := False
      stBoot.bitCntIsFull(ph) := (stBoot.cntCurD6 === U(111, 7 bits))
    }

    corrValPipe := (corrValPipe(7 downto 0) ## inEvalRange).asUInt
    stBoot.cSynIn       := nextLfsr
    stBoot.cTauPipe(0)  := tauCur
    stBoot.cSrPipe(0)   := nextSr
    stBoot.cSynZPipe(0) := False // Computed 1 cycle later from registered cSynIn into cSynZPipe(1)
    stBoot.cSumPipe(0)  := nextSum
    stBoot.cSdcPipe(0)  := stBoot.sdcD6
    stBoot.cSynZPipe(1) := !stBoot.cSynIn.orR
    for (k <- 1 until 6) {
      stBoot.cTauPipe(k)  := stBoot.cTauPipe(k - 1)
      stBoot.cSrPipe(k)   := stBoot.cSrPipe(k - 1)
      if (k >= 2) stBoot.cSynZPipe(k) := stBoot.cSynZPipe(k - 1)
      stBoot.cSumPipe(k)  := stBoot.cSumPipe(k - 1)
      stBoot.cSdcPipe(k)  := stBoot.cSdcPipe(k - 1)
    }

    // Cycle 10 (corrValPipe(5)): Apply first bit flip (pos1) on registered corrector.io.pos1
    stBoot.cFlip1D4  := flipBit112(stBoot.cSrPipe(5), corrector.io.pos1)
    stBoot.cSrD4     := stBoot.cSrPipe(5)
    stBoot.cSynZD4   := stBoot.cSynZPipe(5)
    stBoot.cHitD4    := corrector.io.hit
    stBoot.cPos1D4   := corrector.io.pos1
    stBoot.cPos2D4   := corrector.io.pos2
    stBoot.cTauD4    := stBoot.cTauPipe(5)
    stBoot.cSumLlrD4 := stBoot.cSumPipe(5)
    stBoot.cSdcD4    := stBoot.cSdcPipe(5)

    // Cycle 11 (corrValPipe(6)): Apply second bit flip (pos2) purely into cFlip2D5 (splits flip2 from 4-way MUX!)
    stBoot.cFlip2D5  := flipBit112(stBoot.cFlip1D4, stBoot.cPos2D4)
    stBoot.cFlip1D5  := stBoot.cFlip1D4
    stBoot.cSrD5     := stBoot.cSrD4
    stBoot.cSynZD5   := stBoot.cSynZD4
    stBoot.c1BitD5   := stBoot.cHitD4 && (stBoot.cPos2D4 === U(RomGenerator.EmptyPos, 7 bits)) && io.csr.enable1BitCrc
    stBoot.c2BitD5   := stBoot.cHitD4 && (stBoot.cPos2D4 =/= U(RomGenerator.EmptyPos, 7 bits)) && io.csr.enable2BitCrc
    stBoot.cPos1D5   := stBoot.cPos1D4
    stBoot.cPos2D5   := stBoot.cPos2D4
    stBoot.cTauD5    := stBoot.cTauD4
    stBoot.cSumLlrD5 := stBoot.cSumLlrD4
    stBoot.cSdcD5    := stBoot.cSdcD4

    // Cycle 12 (corrValPipe(7)): Pure 4-way candidate payload select (CSR enables pre-gated in Cycle 11!)
    val candOk   = Bool()
    val errBits  = UInt(2 bits)
    val fixedPay = Bits(112 bits)
    when(stBoot.cSynZD5) {
      candOk   := True
      errBits  := U(0, 2 bits)
      fixedPay := stBoot.cSrD5
    } elsewhen (stBoot.c1BitD5) {
      candOk   := True
      errBits  := U(1, 2 bits)
      fixedPay := stBoot.cFlip1D5
    } elsewhen (stBoot.c2BitD5) {
      candOk   := True
      errBits  := U(2, 2 bits)
      fixedPay := stBoot.cFlip2D5
    } otherwise {
      candOk   := False
      errBits  := U(0, 2 bits)
      fixedPay := stBoot.cSrD5
    }

    stBoot.cCandOkD6 := candOk
    stBoot.cErrD6    := errBits
    stBoot.cPayD6    := fixedPay
    stBoot.cTauD6    := stBoot.cTauD5
    stBoot.cPos1D6   := stBoot.cPos1D5
    stBoot.cPos2D6   := stBoot.cPos2D5
    stBoot.cSumLlrD6 := stBoot.cSumLlrD5
    stBoot.cSdcD6    := stBoot.cSdcD5

    // Cycle 14: Advance candQueueCount on direct registered write
    when(candDoWr) {
      candQueueCount := candQueueCount + 1
    }
  }

  // Unconditional datapath capture for candWrEnD6 & candWrBoot.wrData (eliminates jobStart/clearAll cone; cuts 8.11/8.00 ns!)
  val (structOkUncond, dfValUncond, icaoValUncond) = isValidDf17Df18(stBoot.cPayD6)
  candWrEnD6                   := corrValPipe(8) && stBoot.cCandOkD6 && structOkUncond
  candWrBoot.wrData.tau        := stBoot.cTauD6
  candWrBoot.wrData.payload112 := stBoot.cPayD6
  candWrBoot.wrData.errBits    := stBoot.cErrD6
  candWrBoot.wrData.pos1       := stBoot.cPos1D6
  candWrBoot.wrData.pos2       := stBoot.cPos2D6
  candWrBoot.wrData.sumLlr     := stBoot.cSumLlrD6
  candWrBoot.wrData.sdc        := stBoot.cSdcD6
  candWrBoot.wrData.df         := dfValUncond
  candWrBoot.wrData.icao       := icaoValUncond

  // =========================================================================
  // 3. Post-Pass-2 Validation, Soft Gate, ICAO Cache, Correlation, TOA & C/N0 FSM
  // =========================================================================
  // Duplicate-suppression circular table (8 x 160b in distributed LUT-RAM; eliminates 1,280-FF crossbar)
  val dupValid = Vec(RegInit(False), 8)
  val dupWrPtr = RegInit(U(0, 3 bits))
  val dupMem   = Mem(Bits(160 bits), 8)
  dupMem.addAttribute("ram_style", "distributed")
  dupMem.addAttribute("ramstyle", "MLAB")
  val dupWrEn  = False

  // ICAO cache clear counter (clears 512 entries on startup / softReset so no stale valid bits exist)
  val icaoInitDone = RegInit(False)
  val icaoClearIdx = RegInit(U(0, icaoSetW bits))

  // Post-Pass-2 working regs (BOOT domain)
  val postBoot = new ClockingArea(bootCd) {
    val qIdx        = RegInit(U(0, 5 bits))
    val curCand     = Reg(QueuedCand())
    curCand.tau init 0; curCand.payload112 init 0; curCand.errBits init 0; curCand.pos1 init 0; curCand.pos2 init 0
    curCand.sumLlr init 0; curCand.sdc init 0; curCand.df init 0; curCand.icao init 0

    // Soft gate 0-DSP shift-add multiply & pipelined LLR reads
    val sgStep      = RegInit(U(0, 4 bits))
    val sgThresh    = RegInit(U(0, 24 bits))
    val sgShift     = RegInit(U(0, 24 bits))
    val sgCoeff     = RegInit(U(0, 8 bits))
    val sgAbsReg    = RegInit(U(0, 21 bits))
    val sgLlr1      = RegInit(U(0, 16 bits))
    val sgLlr2      = RegInit(U(0, 16 bits))
    val sgRej1R     = RegInit(False)
    val sgRej2R     = RegInit(False)

    // ICAO check result for current candidate (2 separate way-hit FFs cut 7.98 ns curIcaoHit!)
    val curIcaoHit0 = RegInit(False)
    val curIcaoHit1 = RegInit(False)
    val curIcaoHit  = RegInit(False)

    // 112-bit coherent correlation engine (1-bit FF corrAccEnR/corrAccClrR cut 9.06 ns CE/LSR!)
    val corrBaseTau  = RegInit(U(0, 9 bits))
    val corrBitIdx   = RegInit(U(0, 7 bits))
    val corrAcc      = RegInit(S(0, 28 bits))
    val corrAccEnR   = RegInit(False)
    val corrAccClrR  = RegInit(False)
    val corrMode     = RegInit(U(0, 2 bits)) // 0=cand R(tau), 1=win R(tau-1), 2=win R(tau+1)
    val corrShiftPay = RegInit(B(0, 112 bits))

    // Best winner state & pipelined compare flags (corrGtWinR separates 28b cmp from errBits logic; cuts 8.10 ns!)
    val hasWinner    = RegInit(False)
    val shiftAmbig   = RegInit(False)
    val corrPosR     = RegInit(False)
    val corrGtWinR   = RegInit(False)
    val corrErrLtR   = RegInit(False)
    val corrErrEqR   = RegInit(False)
    val corrDiffPayR = RegInit(False)
    val winCand      = Reg(QueuedCand())
    winCand.tau init 0; winCand.payload112 init 0; winCand.errBits init 0; winCand.pos1 init 0; winCand.pos2 init 0
    winCand.sumLlr init 0; winCand.sdc init 0; winCand.df init 0; winCand.icao init 0
    val winIcaoHit  = RegInit(False)
    val winR0       = RegInit(S(0, 28 bits))
    val winRm       = RegInit(S(0, 28 bits))
    val winRp       = RegInit(S(0, 28 bits))

    // Subsample TOA, pipelined 0-DSP C/N0, & final output
    val toaNumS      = RegInit(S(0, 31 bits))
    val toaSumMp     = RegInit(S(0, 31 bits))
    val toaDenS      = RegInit(S(0, 31 bits))
    val toaNeg       = RegInit(False)
    val toaDenNonNeg = RegInit(True)
    val toaNumAbs    = RegInit(U(0, 31 bits))
    val toaDenAbs    = RegInit(U(1, 31 bits))
    val toaInt       = RegInit(U(0, 48 bits))
    val toaIntM1     = RegInit(U(0, 48 bits))
    val toaIntZero   = RegInit(False)
    val toaRawQ16    = RegInit(U(0, 16 bits))

    // Sequential 8-entry duplicate suppression regs (pipelined read -> diff -> pack -> test -> step)
    val dupScanIdx    = RegInit(U(0, 3 bits))
    val dupEntryVal   = RegInit(False)
    val dupEntryToa   = RegInit(U(0, 48 bits))
    val dupEntryPay   = RegInit(B(0, 112 bits))
    val dupDiffA      = RegInit(U(0, 48 bits))
    val dupDiffB      = RegInit(U(0, 48 bits))
    val dupGe         = RegInit(False)
    val dupEntryDtLo  = RegInit(U(0, 16 bits))
    val dupEntryHiZ   = RegInit(False)
    val dupWithin128  = RegInit(False)
    val dupHitR       = RegInit(False)
    val dupPayEq      = RegInit(False)

    // Registered ICAO cache writeback regs (direct FF -> DP16KD.DIA)
    val icaoWrAddrR  = RegInit(U(0, icaoSetW bits))
    val icaoWrDataR  = RegInit(B(0, 36 bits))
    val icaoUpdRaw   = RegInit(B(0, 36 bits))
    val icaoUpdHit0  = RegInit(False)
    val icaoUpdHit1  = RegInit(False)

    val freqSum33    = RegInit(S(0, 33 bits))
    val cn0SAbs      = RegInit(U(1, 28 bits))
    val cn0SLz       = RegInit(U(27, 5 bits))
    val cn0NormReg   = RegInit(U(0, 28 bits))
    val cn0K         = RegInit(U(0, 8 bits))
    val cn0Y0        = RegInit(U(0, 13 bits))
    val cn0Diff      = RegInit(U(0, 9 bits))
    val cn0Sub       = RegInit(U(0, 8 bits))
    val cn0MulLo     = RegInit(U(0, 17 bits))
    val cn0MulHi     = RegInit(U(0, 17 bits))
    val cn0Frac12    = RegInit(U(0, 14 bits))
    val cn0Log2S     = RegInit(S(0, 16 bits))
    val cn0Log2Diff  = RegInit(S(0, 16 bits))
    val cn0DbProdA   = RegInit(S(0, 33 bits))
    val cn0DbProdB   = RegInit(S(0, 33 bits))
    val cn0DbProd    = RegInit(S(0, 33 bits))
    val cn0SnrRnd    = RegInit(S(0, 20 bits))
    val cn0SnrDb     = RegInit(S(0, 16 bits))

    val outCand     = Reg(Stage5Candidate())
    outCand.payload112 init 0; outCand.df init 0; outCand.errBits init 0; outCand.icaoHit init False
    outCand.shiftAmbig init False; outCand.toaUq48_16 init 0; outCand.freqNormQ1_31 init 0; outCand.cn0DbHzQ8_8 init 0
  }

  // Default memory port controls (muxed cleanly between Pass-2 streaming and Post-Pass-2 FSM)
  dupMem.write(
    address = dupWrPtr,
    data = postBoot.toaInt.asBits ## postBoot.winCand.payload112,
    enable = dupWrEn,
  )
  val postRdEn   = False
  val postRdAddr = U(0, 11 bits)

  mMem.io.wrEn   := io.mfValid && !clearAll
  mMem.io.wrAddr := io.mfIdx
  mMem.io.wrData := io.mfM

  val pass2RdEn   = io.mfValid && (io.mfIdx >= U(896, 11 bits))
  val pass2RdAddr = (io.mfIdx - U(896, 11 bits))
  // Direct registered mMem read port (eliminates 13 failing mMem.ADB* paths: 8.89 ns -> ~3 ns!)
  val mRdEnR   = RegNext(Mux(pass2RdEn, True, postRdEn), init = False)
  val mRdAddrR = new ClockingArea(bootCd) {
    val r = RegNext(Mux(pass2RdEn, pass2RdAddr, postRdAddr), init = U(0, 11 bits))
  }.r
  mMem.io.rdEn   := mRdEnR
  mMem.io.rdAddr := mRdAddrR

  val icaoRdEn   = False
  val icaoRdAddr = U(0, icaoSetW bits)
  val icaoWrEn   = False
  val icaoWrAddr = U(0, icaoSetW bits)
  val icaoWrData = B(0, 36 bits)

  // Local registered CSR mirror + direct registered read/write ports on icaoCacheMem (cuts 8.11 ns ADB10!)
  val csrEnableIcaoR = RegNext(io.csr.enableIcaoCache, init = True)
  val icaoRdEnR      = RegNext(icaoRdEn, init = False)
  val icaoWrEnMuxR   = RegNext(Mux(!icaoInitDone, True, icaoWrEn), init = False)
  val icaoPortBoot = new ClockingArea(bootCd) {
    val rdAddr = RegNext(icaoRdAddr, init = U(0, icaoSetW bits))
    val wrAddr = RegNext(Mux(!icaoInitDone, icaoClearIdx, icaoWrAddr), init = U(0, icaoSetW bits))
    val wrData = RegNext(Mux(!icaoInitDone, B(0, 36 bits), icaoWrData), init = B(0, 36 bits))
  }

  icaoCacheMem.io.rdEn   := icaoRdEnR
  icaoCacheMem.io.rdAddr := icaoPortBoot.rdAddr
  icaoCacheMem.io.wrEn   := icaoWrEnMuxR
  icaoCacheMem.io.wrAddr := icaoPortBoot.wrAddr
  icaoCacheMem.io.wrData := icaoPortBoot.wrData

  when(io.csr.softReset) {
    icaoInitDone := False
    icaoClearIdx := 0
    dupWrPtr     := 0
    for (i <- 0 until 8) dupValid(i) := False
  } elsewhen (!icaoInitDone) {
    when(icaoClearIdx === U(cfg.icaoCacheSets - 1, icaoSetW bits)) {
      icaoInitDone := True
    } otherwise {
      icaoClearIdx := icaoClearIdx + 1
    }
  }

  toaDiv.io.start := False; toaDiv.io.num := 0; toaDiv.io.den := 1
  io.candOut.valid   := False
  io.candOut.payload := postBoot.outCand

  // Dedicated 1-bit-FF-gated correlation accumulator & shifter (eliminates corrBitIdx>=3 & 5-state CE/LSR tree!)
  postBoot.corrAccClrR := False
  when(clearAll) {
    postBoot.corrAccEnR := False
  } elsewhen (postBoot.corrAccClrR) {
    postBoot.corrAcc := 0
  } elsewhen (postBoot.corrAccEnR) {
    val accBit = postBoot.corrShiftPay(111)
    val mExt   = mMem.io.rdData.resize(28 bits)
    postBoot.corrAcc      := Mux(accBit, postBoot.corrAcc + mExt, postBoot.corrAcc - mExt)
    postBoot.corrShiftPay := postBoot.corrShiftPay(110 downto 0) ## False
  }

  // Post-Pass-2 State Machine (pipelined TOA & 0-DSP C/N0 for 128+ MHz closure)
  val cn0LutY0Vec   = Vec(FixedPointOps.pwlLog2Lut.take(16).map(v => U(v, 13 bits)))
  val cn0LutDiffVec = Vec((0 until 16).map(i => U(FixedPointOps.pwlLog2Lut(i + 1) - FixedPointOps.pwlLog2Lut(i), 9 bits)))

  val postFsm = new StateMachine {
    setEncoding(binaryOneHot)
    val sIdle          = new State with EntryPoint
    val sNextCand      = new State
    val sNextCandDec   = new State
    val sSoftGate      = new State
    val sSoftGateDec   = new State
    val sIcaoRead      = new State
    val sIcaoWait1     = new State
    val sIcaoWait2     = new State
    val sIcaoTag       = new State
    val sIcaoDec       = new State
    val sCorrStart     = new State
    val sCorrRun       = new State
    val sCorrDrain1    = new State
    val sCorrDrain2    = new State
    val sCorrDrain3    = new State
    val sCorrFinish    = new State
    val sCorrCommit    = new State
    val sToaSetup1a    = new State
    val sToaSetup1b    = new State
    val sToaSetup1c    = new State
    val sToaSetup2     = new State
    val sToaWait       = new State
    val sToaFinish     = new State
    val sDupInit       = new State
    val sDupRead       = new State
    val sDupDiff       = new State
    val sDupPack       = new State
    val sDupTest       = new State
    val sDupStep       = new State
    val sDupRecord     = new State
    val sCn0Step0      = new State
    val sCn0Step1a     = new State
    val sCn0Step1b     = new State
    val sCn0Step2a     = new State
    val sCn0Step2b     = new State
    val sCn0Step2c     = new State
    val sCn0Step2d     = new State
    val sCn0Step3a     = new State
    val sCn0Step3b     = new State
    val sCn0Step4a1    = new State
    val sCn0Step4a2    = new State
    val sCn0Step4b     = new State
    val sIcaoUpdRead   = new State
    val sIcaoUpdWait1  = new State
    val sIcaoUpdWait2  = new State
    val sIcaoUpdCalc1  = new State
    val sIcaoUpdCalc2  = new State
    val sIcaoUpdWrite  = new State
    val sEmit          = new State

    sIdle.whenIsActive {
      when(p2DonePipe(16) && (candQueueCount > 0)) {
        postBoot.qIdx       := 0
        postBoot.hasWinner  := False
        postBoot.shiftAmbig := False
        goto(sNextCand)
      }
    }

    sNextCand.whenIsActive {
      // Unconditional candQueueMem read eliminates qIdx>=candQueueCount from 217-bit curCand.CE (cuts 7.88 ns!)
      postBoot.curCand := candQueueMem.readAsync(postBoot.qIdx(3 downto 0))
      when(postBoot.qIdx >= candQueueCount) {
        when(postBoot.hasWinner) {
          // Compute R(winTau - 1) then R(winTau + 1) via unconditional sCorrStart trampoline
          postBoot.corrMode := U(1, 2 bits)
          goto(sCorrStart)
        } otherwise {
          goto(sIdle)
        }
      } otherwise {
        postBoot.qIdx := postBoot.qIdx + 1
        goto(sNextCandDec)
      }
    }

    sNextCandDec.whenIsActive {
      // Set corrMode=0 unconditionally here (eliminates CSR/ICAO logic from corrMode.LSR; cuts 8.11 ns!)
      postBoot.corrMode := U(0, 2 bits)
      when((postBoot.curCand.errBits === U(2, 2 bits)) && io.csr.enableSoftGate) {
        postBoot.sgStep   := 0
        postBoot.sgThresh := 0
        postBoot.sgShift  := postBoot.curCand.sumLlr(postBoot.curCand.sumLlr.getWidth - 1 downto 7).resize(16 bits).resize(24 bits)
        postBoot.sgCoeff  := io.csr.softGateCoeff
        goto(sSoftGate)
      } otherwise {
        goto(sIcaoRead)
      }
    }

    // Soft-magnitude gate (8 cycles: computes softGateCoeff * (sumLlr >> 7) + reads pos1 & pos2 LLRs)
    sSoftGate.whenIsActive {
      val step = postBoot.sgStep
      // 0-DSP 8-cycle shift-register multiply: softGateCoeff(8b) * meanApprox(16b) (0 barrel shifter!)
      when(step < U(8, 4 bits)) {
        when(postBoot.sgCoeff(0)) {
          postBoot.sgThresh := postBoot.sgThresh + postBoot.sgShift
        }
        postBoot.sgShift := (postBoot.sgShift(22 downto 0) ## False).asUInt
        postBoot.sgCoeff := (False ## postBoot.sgCoeff(7 downto 1)).asUInt
      }
      // Overlap 2 mMem reads at step 0 (pos1) and step 1 (pos2) -> 3-cyc mMem rdData valid at step 3 & step 4!
      when(step === U(0, 4 bits)) {
        postRdEn   := True
        postRdAddr := (postBoot.curCand.tau.resize(11 bits) + (postBoot.curCand.pos1.resize(11 bits) |<< 3))
      } elsewhen (step === U(1, 4 bits)) {
        postRdEn   := True
        postRdAddr := (postBoot.curCand.tau.resize(11 bits) + (postBoot.curCand.pos2.resize(11 bits) |<< 3))
      }
      // Pipelined |m| -> satUnsigned(>>4): sgAbsReg valid at step 4 & step 5
      postBoot.sgAbsReg := mMem.io.rdData.abs
      when(step === U(4, 4 bits)) {
        postBoot.sgLlr1 := FixedPointOps.satUnsigned(postBoot.sgAbsReg(20 downto 4), 16)
      } elsewhen (step === U(5, 4 bits)) {
        postBoot.sgLlr2 := FixedPointOps.satUnsigned(postBoot.sgAbsReg(20 downto 4), 16)
      }

      when(step === U(8, 4 bits)) {
        val l1x128 = (postBoot.sgLlr1.resize(24 bits) |<< 7)
        val l2x128 = (postBoot.sgLlr2.resize(24 bits) |<< 7)
        postBoot.sgRej1R := (l1x128 >= postBoot.sgThresh)
        postBoot.sgRej2R := (l2x128 >= postBoot.sgThresh)
        goto(sSoftGateDec)
      } otherwise {
        postBoot.sgStep := step + 1
      }
    }

    sSoftGateDec.whenIsActive {
      when(postBoot.sgRej1R || postBoot.sgRej2R) {
        goto(sNextCand) // Rejected by soft gate!
      } otherwise {
        goto(sIcaoRead)
      }
    }

    sIcaoRead.whenIsActive {
      when(csrEnableIcaoR && icaoInitDone) {
        icaoRdEn   := True
        icaoRdAddr := postBoot.curCand.icao(icaoSetW - 1 downto 0).asUInt
        goto(sIcaoWait1)
      } otherwise {
        postBoot.curIcaoHit0 := False
        postBoot.curIcaoHit1 := False
        postBoot.curIcaoHit  := False
        goto(sCorrStart)
      }
    }

    sIcaoWait1.whenIsActive {
      goto(sIcaoWait2)
    }

    sIcaoWait2.whenIsActive {
      goto(sIcaoTag)
    }

    sIcaoTag.whenIsActive {
      val raw = icaoCacheMem.io.rdData
      val tag = postBoot.curCand.icao(23 downto icaoSetW)
      postBoot.curIcaoHit0 := raw(15) && (raw(14 downto 0) === tag)
      postBoot.curIcaoHit1 := raw(31) && (raw(30 downto 16) === tag)
      goto(sIcaoDec)
    }

    sIcaoDec.whenIsActive {
      val hitAny     = postBoot.curIcaoHit0 || postBoot.curIcaoHit1
      val reject2Bit = (postBoot.curCand.errBits >= U(2, 2 bits)) && io.csr.requireIcaoHit2Bit && !hitAny
      postBoot.curIcaoHit := hitAny
      when(reject2Bit) {
        goto(sNextCand)
      } otherwise {
        goto(sCorrStart)
      }
    }

    // Unconditional 1-cycle trampoline loading corr* regs from 1-hot state FF
    sCorrStart.whenIsActive {
      switch(postBoot.corrMode) {
        is(U(0, 2 bits)) {
          postBoot.corrBaseTau  := postBoot.curCand.tau
          postBoot.corrShiftPay := postBoot.curCand.payload112
        }
        is(U(1, 2 bits)) {
          postBoot.corrBaseTau  := (postBoot.winCand.tau - U(1, 9 bits))
          postBoot.corrShiftPay := postBoot.winCand.payload112
        }
        default {
          postBoot.corrBaseTau  := (postBoot.winCand.tau + U(1, 9 bits))
          postBoot.corrShiftPay := postBoot.winCand.payload112
        }
      }
      postBoot.corrBitIdx  := 0
      postBoot.corrAccClrR := True
      postBoot.corrAccEnR  := False
      goto(sCorrRun)
    }

    // 112-bit 0-mult coherent correlation engine (3-cycle registered mMem read + 1-bit FF corrAccEnR)
    sCorrRun.whenIsActive {
      val i = postBoot.corrBitIdx
      postRdEn   := True
      postRdAddr := (postBoot.corrBaseTau.resize(11 bits) + (i.resize(11 bits) |<< 3))

      when(i === U(2, 7 bits)) {
        postBoot.corrAccEnR := True
      }

      when(i === U(111, 7 bits)) {
        goto(sCorrDrain1)
      } otherwise {
        postBoot.corrBitIdx := i + 1
      }
    }

    sCorrDrain1.whenIsActive {
      goto(sCorrDrain2)
    }

    sCorrDrain2.whenIsActive {
      goto(sCorrDrain3)
    }

    sCorrDrain3.whenIsActive {
      postBoot.corrAccEnR := False
      goto(sCorrFinish)
    }

    sCorrFinish.whenIsActive {
      switch(postBoot.corrMode) {
        is(U(0, 2 bits)) {
          // Separate pure 28b corrAcc > winR0 compare from errBits combine (cuts 8.10 ns corrBetterR!)
          postBoot.corrPosR     := (postBoot.corrAcc > 0)
          postBoot.corrGtWinR   := (postBoot.corrAcc > postBoot.winR0)
          postBoot.corrErrLtR   := (postBoot.curCand.errBits < postBoot.winCand.errBits)
          postBoot.corrErrEqR   := (postBoot.curCand.errBits === postBoot.winCand.errBits)
          postBoot.corrDiffPayR := postBoot.hasWinner && (postBoot.winCand.payload112 =/= postBoot.curCand.payload112)
          goto(sCorrCommit)
        }
        is(U(1, 2 bits)) {
          postBoot.winRm    := postBoot.corrAcc
          postBoot.corrMode := U(2, 2 bits)
          goto(sCorrStart)
        }
        default {
          postBoot.winRp := postBoot.corrAcc
          goto(sToaSetup1a)
        }
      }
    }

    sCorrCommit.whenIsActive {
      val better = !postBoot.hasWinner || postBoot.corrErrLtR || (postBoot.corrErrEqR && postBoot.corrGtWinR)
      when(postBoot.corrPosR) {
        when(postBoot.corrDiffPayR) {
          postBoot.shiftAmbig := True
        }
        when(better) {
          postBoot.hasWinner  := True
          postBoot.winCand    := postBoot.curCand
          postBoot.winIcaoHit := postBoot.curIcaoHit
          postBoot.winR0      := postBoot.corrAcc
        }
      }
      goto(sNextCand)
    }

    // Parabolic subsample TOA: 1 carry per cycle (cuts 9.36 ns 3-serial-carry sToaSetup1!)
    sToaSetup1a.whenIsActive {
      postBoot.toaNumS  := postBoot.winRm.resize(31 bits) - postBoot.winRp.resize(31 bits)
      postBoot.toaSumMp := postBoot.winRm.resize(31 bits) + postBoot.winRp.resize(31 bits)
      postBoot.toaInt   := stBoot.jobDisp.startSampleCnt + postBoot.winCand.tau.resize(48 bits)
      goto(sToaSetup1b)
    }

    sToaSetup1b.whenIsActive {
      val denRaw = postBoot.toaSumMp - (postBoot.winR0.resize(31 bits) |<< 1)
      postBoot.toaDenS    := (denRaw |<< 1)
      postBoot.toaNeg     := (postBoot.toaNumS >= 0) // denS < 0 => delta > 0 iff numS < 0
      postBoot.toaNumAbs  := postBoot.toaNumS.abs.resize(31 bits)
      postBoot.toaIntZero := (postBoot.toaInt === 0)
      goto(sToaSetup1c)
    }

    sToaSetup1c.whenIsActive {
      postBoot.toaDenNonNeg := (postBoot.toaDenS >= 0)
      postBoot.toaDenAbs    := (-postBoot.toaDenS).asUInt.resize(31 bits)
      goto(sToaSetup2)
    }

    sToaSetup2.whenIsActive {
      // Unconditional subtract eliminates 48-bit toaIntM1.LSR (sToaFinish gates on toaIntZero!)
      postBoot.toaIntM1 := (postBoot.toaInt - U(1, 48 bits))
      when(postBoot.toaDenNonNeg) {
        postBoot.outCand.toaUq48_16 := (postBoot.toaInt.resize(64 bits) |<< 16)
        goto(sDupInit)
      } otherwise {
        toaDiv.io.start := True
        toaDiv.io.num   := postBoot.toaNumAbs
        toaDiv.io.den   := postBoot.toaDenAbs
        goto(sToaWait)
      }
    }

    sToaWait.whenIsActive {
      when(toaDiv.io.done) {
        postBoot.toaRawQ16 := Mux(toaDiv.io.quot > U(32768, 16 bits), U(32768, 16 bits), toaDiv.io.quot)
        goto(sToaFinish)
      }
    }

    sToaFinish.whenIsActive {
      val rawQ16  = postBoot.toaRawQ16
      val negFrac = (U(0, 16 bits) - rawQ16) // 65536 - rawQ16 mod 2^16
      val toaPos  = (postBoot.toaInt.asBits ## rawQ16.asBits).asUInt
      val toaNegV = Mux(
        rawQ16 === 0,
        (postBoot.toaInt.asBits ## B(0, 16 bits)).asUInt,
        Mux(postBoot.toaIntZero, U(0, 64 bits), (postBoot.toaIntM1.asBits ## negFrac.asBits).asUInt),
      )
      postBoot.outCand.toaUq48_16 := Mux(postBoot.toaNeg, toaNegV, toaPos)
      goto(sDupInit)
    }

    // Sequential 8-entry duplicate suppression (pipelined read -> diff -> pack -> test cuts 11.35 ns!)
    sDupInit.whenIsActive {
      postBoot.dupScanIdx := 0
      goto(sDupRead)
    }

    sDupRead.whenIsActive {
      val idx      = postBoot.dupScanIdx
      val dupEntry = dupMem.readAsync(idx)
      postBoot.dupEntryVal := dupValid(idx)
      postBoot.dupEntryToa := dupEntry(159 downto 112).asUInt
      postBoot.dupEntryPay := dupEntry(111 downto 0)
      goto(sDupDiff)
    }

    sDupDiff.whenIsActive {
      val diffSigned = postBoot.toaInt.intoSInt - postBoot.dupEntryToa.intoSInt // 49b signed
      postBoot.dupGe    := !diffSigned.msb
      postBoot.dupDiffA := diffSigned(47 downto 0).asUInt
      postBoot.dupDiffB := (postBoot.dupEntryToa - postBoot.toaInt)
      postBoot.dupPayEq := (postBoot.dupEntryPay === postBoot.winCand.payload112)
      goto(sDupPack)
    }

    sDupPack.whenIsActive {
      val dt48 = Mux(postBoot.dupGe, postBoot.dupDiffA, postBoot.dupDiffB)
      postBoot.dupEntryHiZ  := !dt48(47 downto 16).orR
      postBoot.dupEntryDtLo := dt48(15 downto 0)
      postBoot.dupWithin128 := (dt48(15 downto 0) <= U(128, 16 bits))
      goto(sDupTest)
    }

    sDupTest.whenIsActive {
      val within = postBoot.dupEntryHiZ && (postBoot.dupEntryDtLo <= io.csr.dupSuppressSamples)
      postBoot.dupHitR := postBoot.dupEntryVal && within && (postBoot.dupPayEq || postBoot.dupWithin128)
      goto(sDupStep)
    }

    sDupStep.whenIsActive {
      when(postBoot.dupHitR) {
        goto(sIdle) // Suppress shift/multi-trigger duplicate!
      } elsewhen (postBoot.dupScanIdx === U(7, 3 bits)) {
        goto(sDupRecord)
      } otherwise {
        postBoot.dupScanIdx := postBoot.dupScanIdx + 1
        goto(sDupRead)
      }
    }

    sDupRecord.whenIsActive {
      // Record emission in circular duplicate table & start pipelined C/N0 (split freq add -> sat!)
      dupValid(dupWrPtr) := True
      dupWrEn            := True
      dupWrPtr           := dupWrPtr + 1

      val sAbs = Mux(postBoot.winCand.sdc === 0, U(1, 28 bits), postBoot.winCand.sdc.abs)

      postBoot.outCand.payload112 := postBoot.winCand.payload112
      postBoot.outCand.df         := postBoot.winCand.df
      postBoot.outCand.errBits    := postBoot.winCand.errBits
      postBoot.outCand.icaoHit    := postBoot.winIcaoHit
      postBoot.outCand.shiftAmbig := postBoot.shiftAmbig
      postBoot.freqSum33          := stBoot.jobDisp.freqNormQ1_31.resize(33 bits) + io.csr.loOffsetQ1_31.resize(33 bits)
      postBoot.cn0SAbs            := sAbs
      goto(sCn0Step0)
    }

    // C/N0 Step 0: Tree-CLZ on registered |S_dc| + saturate freqNormQ1_31
    sCn0Step0.whenIsActive {
      postBoot.outCand.freqNormQ1_31 := FixedPointOps.satSigned(postBoot.freqSum33, 32)
      postBoot.cn0SLz                := FixedPointOps.clzUInt(postBoot.cn0SAbs)
      goto(sCn0Step1a)
    }

    // C/N0 Step 1a..1b: Split 28b barrel shift from 16-entry LUT lookup (cuts 8.24 ns cn0Diff/cn0Y0!)
    sCn0Step1a.whenIsActive {
      postBoot.cn0K       := (U(27, 5 bits) - postBoot.cn0SLz).resize(8 bits)
      postBoot.cn0NormReg := (postBoot.cn0SAbs |<< postBoot.cn0SLz).resize(28 bits)
      goto(sCn0Step1b)
    }

    sCn0Step1b.whenIsActive {
      val frac12 = postBoot.cn0NormReg(26 downto 15)
      val seg    = frac12(11 downto 8)
      postBoot.cn0Y0   := cn0LutY0Vec(seg)
      postBoot.cn0Diff := cn0LutDiffVec(seg)
      postBoot.cn0Sub  := frac12(7 downto 0)
      goto(sCn0Step2a)
    }

    // C/N0 Step 2a..2d: Pipelined 0-DSP PWL log2(|S_dc|) & 2*log2(|S_dc|) - log2_nf (cuts 19.7 ns path!)
    sCn0Step2a.whenIsActive {
      val a9    = postBoot.cn0Diff
      val b8    = postBoot.cn0Sub
      val terms = (0 until 8).map(bit => Mux(b8(bit), a9.resize(17 bits) |<< bit, U(0, 17 bits)))
      postBoot.cn0MulLo := (terms(0) + terms(1)) + (terms(2) + terms(3))
      postBoot.cn0MulHi := (terms(4) + terms(5)) + (terms(6) + terms(7))
      goto(sCn0Step2b)
    }

    sCn0Step2b.whenIsActive {
      val interpSum = postBoot.cn0MulLo + postBoot.cn0MulHi + U(128, 17 bits)
      val interp    = interpSum(16 downto 8)
      postBoot.cn0Frac12 := (postBoot.cn0Y0 + interp.resize(13 bits)).resize(14 bits)
      goto(sCn0Step2c)
    }

    sCn0Step2c.whenIsActive {
      val fracQ08 = FixedPointOps.roundConvergentShift(postBoot.cn0Frac12.intoSInt, 4)
      postBoot.cn0Log2S := ((postBoot.cn0K.intoSInt.resize(16 bits) |<< 8) + fracQ08.resize(16 bits)).resize(16 bits)
      goto(sCn0Step2d)
    }

    sCn0Step2d.whenIsActive {
      postBoot.cn0Log2Diff := FixedPointOps.satSigned((postBoot.cn0Log2S.resize(17 bits) |<< 1) - stBoot.jobDisp.log2NfQ8_8.resize(17 bits), 16)
      goto(sCn0Step3a)
    }

    // C/N0 Step 3a..3b: Pipelined 0-DSP binary-decomposition shift-add multiply by 49321 (cuts 18.75 ns path)
    sCn0Step3a.whenIsActive {
      val x = postBoot.cn0Log2Diff.resize(33 bits)
      postBoot.cn0DbProdA := (x |<< 15) + (x |<< 14) + (x |<< 7)
      postBoot.cn0DbProdB := (x |<< 5) + (x |<< 3) + x
      goto(sCn0Step3b)
    }

    sCn0Step3b.whenIsActive {
      postBoot.cn0DbProd := postBoot.cn0DbProdA + postBoot.cn0DbProdB
      goto(sCn0Step4a1)
    }

    // C/N0 Step 4a1..4a2..4b: Split convergent round -> sat -> K_cal (cuts 7.94 ns cn0SnrDb!)
    sCn0Step4a1.whenIsActive {
      postBoot.cn0SnrRnd := FixedPointOps.roundConvergentShift(postBoot.cn0DbProd, 14)
      goto(sCn0Step4a2)
    }

    sCn0Step4a2.whenIsActive {
      postBoot.cn0SnrDb := FixedPointOps.satSigned(postBoot.cn0SnrRnd, 16)
      goto(sCn0Step4b)
    }

    sCn0Step4b.whenIsActive {
      val cn0Q8_8 = FixedPointOps.satSigned(postBoot.cn0SnrDb.resize(17 bits) + S(cfg.cn0CalQ8_8, 17 bits), 16)
      postBoot.outCand.cn0DbHzQ8_8 := cn0Q8_8

      when(csrEnableIcaoR && icaoInitDone && (postBoot.winCand.errBits <= U(1, 2 bits))) {
        goto(sIcaoUpdRead)
      } otherwise {
        goto(sEmit)
      }
    }

    sIcaoUpdRead.whenIsActive {
      icaoRdEn   := True
      icaoRdAddr := postBoot.winCand.icao(icaoSetW - 1 downto 0).asUInt
      goto(sIcaoUpdWait1)
    }

    sIcaoUpdWait1.whenIsActive {
      goto(sIcaoUpdWait2)
    }

    sIcaoUpdWait2.whenIsActive {
      goto(sIcaoUpdCalc1)
    }

    // Split tag compare from 36-bit cache line pack (cuts 8.01 ns icaoWrDataR!)
    sIcaoUpdCalc1.whenIsActive {
      val raw = icaoCacheMem.io.rdData
      val tag = postBoot.winCand.icao(23 downto icaoSetW)
      postBoot.icaoUpdRaw  := raw
      postBoot.icaoUpdHit0 := raw(15) && (raw(14 downto 0) === tag)
      postBoot.icaoUpdHit1 := raw(31) && (raw(30 downto 16) === tag)
      goto(sIcaoUpdCalc2)
    }

    sIcaoUpdCalc2.whenIsActive {
      val raw  = postBoot.icaoUpdRaw
      val tag  = postBoot.winCand.icao(23 downto icaoSetW)
      val w0   = raw(15 downto 0)
      val w1   = raw(31 downto 16)
      val plru = raw(32)
      val newE = True ## tag

      val nextW0   = Bits(16 bits)
      val nextW1   = Bits(16 bits)
      val nextPlru = Bool()
      when(postBoot.icaoUpdHit0) {
        nextW0 := w0; nextW1 := w1; nextPlru := True
      } elsewhen (postBoot.icaoUpdHit1) {
        nextW0 := w0; nextW1 := w1; nextPlru := False
      } elsewhen (!plru) {
        nextW0 := newE; nextW1 := w1; nextPlru := True
      } otherwise {
        nextW0 := w0; nextW1 := newE; nextPlru := False
      }

      postBoot.icaoWrAddrR := postBoot.winCand.icao(icaoSetW - 1 downto 0).asUInt
      postBoot.icaoWrDataR := B(0, 3 bits) ## nextPlru ## nextW1 ## nextW0
      goto(sIcaoUpdWrite)
    }

    sIcaoUpdWrite.whenIsActive {
      icaoWrEn   := True
      icaoWrAddr := postBoot.icaoWrAddrR
      icaoWrData := postBoot.icaoWrDataR
      goto(sEmit)
    }

    sEmit.whenIsActive {
      io.candOut.valid := True
      goto(sIdle)
    }

    always {
      when(clearAll || io.jobStart) {
        goto(sIdle)
      }
    }
  }

  io.busy := !postFsm.isActive(postFsm.sIdle) || p2DonePipe.orR || sValD1 || sValD2 || sValD3 || sValD4 || corrValPipe.orR || candWrEnD6
}
