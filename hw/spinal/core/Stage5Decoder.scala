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
  // Delay stream by 2 cycles so mMem[mfIdx - 896] read aligns with sliding CRC update
  val sValD1 = RegInit(False)
  val sValD2 = RegInit(False)
  val clearAll = io.csr.softReset || io.jobAbort

  when(clearAll || io.jobStart) {
    sValD1 := False; sValD2 := False
  } otherwise {
    sValD1 := io.mfValid; sValD2 := sValD1
  }

  val stBoot = new ClockingArea(bootCd) {
    val jobDisp = Reg(Stage3Dispatch())
    jobDisp.startSampleCnt init 0; jobDisp.freqNormQ1_31 init 0; jobDisp.log2NfQ8_8 init 0

    val idxD1  = RegNext(io.mfIdx, init = U(0, 11 bits))
    val idxD2  = RegNext(idxD1, init = U(0, 11 bits))
    val bitD1  = RegNext(!io.mfM.msb, init = False) // hard_bit = (m >= 0)
    val bitD2  = RegNext(bitD1, init = False)
    val llrD1  = RegNext(io.mfLlr, init = U(0, 16 bits))
    val llrD2  = RegNext(llrD1, init = U(0, 16 bits))
    val sdcD1  = RegNext(io.mfSdc, init = S(0, 28 bits))
    val sdcD2  = RegNext(sdcD1, init = S(0, 28 bits))

    // 8-phase sliding CRC-24 state (reset fresh on every io.jobStart)
    val lfsr   = Vec(RegInit(B(0, 24 bits)), 8)
    val sr112  = Vec(RegInit(B(0, 112 bits)), 8)
    val sumLlr = Vec(RegInit(U(0, 23 bits)), 8)
    val bitCnt = Vec(RegInit(U(0, 7 bits)), 8)

    // Pipeline registers aligning 2-cycle CrcCorrector lookup
    val cTauD1    = RegInit(U(0, 9 bits)); val cTauD2 = RegInit(U(0, 9 bits))
    val cSrD1     = RegInit(B(0, 112 bits)); val cSrD2 = RegInit(B(0, 112 bits))
    val cSynZD1   = RegInit(False); val cSynZD2 = RegInit(False)
    val cSumLlrD1 = RegInit(U(0, 23 bits)); val cSumLlrD2 = RegInit(U(0, 23 bits))
    val cSdcD1    = RegInit(S(0, 28 bits)); val cSdcD2 = RegInit(S(0, 28 bits))
  }

  // Candidate Queue (16 entries in BOOT regs — typical burst has 1..3 valid CRC hits)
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
  val candQueue = new ClockingArea(bootCd) {
    val entries = Vec(Reg(QueuedCand()), 16)
    for (e <- entries) {
      e.tau init 0; e.payload112 init 0; e.errBits init 0; e.pos1 init 0; e.pos2 init 0
      e.sumLlr init 0; e.sdc init 0; e.df init 0; e.icao init 0
    }
  }

  // Valid pipeline for 2-cycle CrcCorrector lookup
  val corrValD1 = RegInit(False)
  val corrValD2 = RegInit(False)
  // Delay pass2Done by 5 cycles so all Cycle-4 candidates finish pushing into candQueue
  val p2DonePipe = RegInit(U(0, 5 bits))

  when(clearAll || io.jobStart) {
    corrValD1  := False
    corrValD2  := False
    p2DonePipe := 0
  } otherwise {
    p2DonePipe := (p2DonePipe(3 downto 0) ## io.pass2Done).asUInt
  }

  // Streaming CRC-24 update (Cycle 2)
  val ph       = stBoot.idxD2(2 downto 0)
  val cntCur   = stBoot.bitCnt(ph)
  val srCur    = stBoot.sr112(ph)
  val lfsrCur  = stBoot.lfsr(ph)
  val sumCur   = stBoot.sumLlr(ph)
  val bIn      = stBoot.bitD2
  val lIn      = stBoot.llrD2
  val lOut     = FixedPointOps.satUnsigned((mMem.io.rdData.abs >> 4), 16)

  val nextSr   = (srCur(110 downto 0) ## bIn)
  val stepLfsr = crc24Step(lfsrCur, bIn)
  val isFull   = cntCur === U(112, 7 bits)
  val bOut     = srCur(111)
  val nextLfsr = Mux(isFull && bOut, stepLfsr ^ B(RomGenerator.crc24C112, 24 bits), stepLfsr)
  val nextSum  = Mux(isFull, (sumCur + lIn.resize(23 bits) - lOut.resize(23 bits)), (sumCur + lIn.resize(23 bits)))

  // Evaluate symmetric 256 alignments: tau = idxD2 - 888 in [1..256] <=> idxD2 in [889..1144]
  val inEvalRange = sValD2 && (stBoot.idxD2 >= U(889, 11 bits)) && (stBoot.idxD2 <= U(1144, 11 bits))
  val tauCur      = (stBoot.idxD2 - U(888, 11 bits)).resize(9 bits)

  corrector.io.inValid  := inEvalRange
  corrector.io.syndrome := nextLfsr

  when(io.jobStart) {
    stBoot.jobDisp := io.jobDispatch
    candQueueCount := 0
    for (p <- 0 until 8) {
      stBoot.lfsr(p)   := B(0, 24 bits)
      stBoot.sr112(p)  := B(0, 112 bits)
      stBoot.sumLlr(p) := U(0, 23 bits)
      stBoot.bitCnt(p) := U(0, 7 bits)
    }
  } elsewhen (clearAll) {
    candQueueCount := 0
  } otherwise {
    when(sValD2) {
      stBoot.sr112(ph)  := nextSr
      stBoot.lfsr(ph)   := nextLfsr
      stBoot.sumLlr(ph) := nextSum
      when(!isFull) {
        stBoot.bitCnt(ph) := cntCur + 1
      }
    }

    corrValD1        := inEvalRange
    corrValD2        := corrValD1
    stBoot.cTauD1    := tauCur; stBoot.cTauD2 := stBoot.cTauD1
    stBoot.cSrD1     := nextSr; stBoot.cSrD2 := stBoot.cSrD1
    stBoot.cSynZD1   := !nextLfsr.orR; stBoot.cSynZD2 := stBoot.cSynZD1
    stBoot.cSumLlrD1 := nextSum; stBoot.cSumLlrD2 := stBoot.cSumLlrD1
    stBoot.cSdcD1    := stBoot.sdcD2; stBoot.cSdcD2 := stBoot.cSdcD1

    // Cycle 4: Check CrcCorrector output + DF17/DF18 structural validity -> enqueue candidate
    when(corrValD2) {
      val synZero   = stBoot.cSynZD2
      val is1BitHit = corrector.io.hit && (corrector.io.pos2 === U(RomGenerator.EmptyPos, 7 bits))
      val is2BitHit = corrector.io.hit && (corrector.io.pos2 =/= U(RomGenerator.EmptyPos, 7 bits))

      val flip1     = flipBit112(stBoot.cSrD2, corrector.io.pos1)
      val flip2     = flipBit112(flip1, corrector.io.pos2)

      val candOk   = Bool()
      val errBits  = UInt(2 bits)
      val fixedPay = Bits(112 bits)
      when(synZero) {
        candOk   := True
        errBits  := U(0, 2 bits)
        fixedPay := stBoot.cSrD2
      } elsewhen (is1BitHit && io.csr.enable1BitCrc) {
        candOk   := True
        errBits  := U(1, 2 bits)
        fixedPay := flip1
      } elsewhen (is2BitHit && io.csr.enable2BitCrc) {
        candOk   := True
        errBits  := U(2, 2 bits)
        fixedPay := flip2
      } otherwise {
        candOk   := False
        errBits  := U(0, 2 bits)
        fixedPay := stBoot.cSrD2
      }

      val (structOk, dfVal, icaoVal) = isValidDf17Df18(fixedPay)
      when(candOk && structOk && (candQueueCount < U(16, 5 bits))) {
        val slot = candQueue.entries(candQueueCount(3 downto 0))
        slot.tau        := stBoot.cTauD2
        slot.payload112 := fixedPay
        slot.errBits    := errBits
        slot.pos1       := corrector.io.pos1
        slot.pos2       := corrector.io.pos2
        slot.sumLlr     := stBoot.cSumLlrD2
        slot.sdc        := stBoot.cSdcD2
        slot.df         := dfVal
        slot.icao       := icaoVal
        candQueueCount  := candQueueCount + 1
      }
    }
  }

  // =========================================================================
  // 3. Post-Pass-2 Validation, Soft Gate, ICAO Cache, Correlation, TOA & C/N0 FSM
  // =========================================================================
  // Duplicate-suppression circular buffer (8 recent emissions)
  val dupValid = Vec(RegInit(False), 8)
  val dupWrPtr = RegInit(U(0, 3 bits))
  val dupBoot = new ClockingArea(bootCd) {
    val toa = Vec(RegInit(U(0, 48 bits)), 8)
    val pay = Vec(RegInit(B(0, 112 bits)), 8)
  }

  // ICAO cache clear counter (clears 512 entries on startup / softReset so no stale valid bits exist)
  val icaoInitDone = RegInit(False)
  val icaoClearIdx = RegInit(U(0, icaoSetW bits))

  // Post-Pass-2 working regs (BOOT domain)
  val postBoot = new ClockingArea(bootCd) {
    val qIdx        = RegInit(U(0, 5 bits))
    val curCand     = Reg(QueuedCand())
    curCand.tau init 0; curCand.payload112 init 0; curCand.errBits init 0; curCand.pos1 init 0; curCand.pos2 init 0
    curCand.sumLlr init 0; curCand.sdc init 0; curCand.df init 0; curCand.icao init 0

    // Soft gate 0-DSP shift-add multiply & LLR reads
    val sgStep      = RegInit(U(0, 4 bits))
    val sgThresh    = RegInit(U(0, 24 bits))
    val sgLlr1      = RegInit(U(0, 16 bits))
    val sgLlr2      = RegInit(U(0, 16 bits))

    // ICAO check result for current candidate
    val curIcaoHit  = RegInit(False)

    // 112-bit coherent correlation engine
    val corrBaseTau = RegInit(U(0, 9 bits))
    val corrBitIdx  = RegInit(U(0, 7 bits))
    val corrAcc     = RegInit(S(0, 28 bits))
    val corrMode    = RegInit(U(0, 2 bits)) // 0=cand R(tau), 1=win R(tau-1), 2=win R(tau+1)

    // Best winner state
    val hasWinner   = RegInit(False)
    val shiftAmbig  = RegInit(False)
    val winCand     = Reg(QueuedCand())
    winCand.tau init 0; winCand.payload112 init 0; winCand.errBits init 0; winCand.pos1 init 0; winCand.pos2 init 0
    winCand.sumLlr init 0; winCand.sdc init 0; winCand.df init 0; winCand.icao init 0
    val winIcaoHit  = RegInit(False)
    val winR0       = RegInit(S(0, 28 bits))
    val winRm       = RegInit(S(0, 28 bits))
    val winRp       = RegInit(S(0, 28 bits))

    // Subsample TOA & final output
    val toaNeg      = RegInit(False)
    val toaInt      = RegInit(U(0, 48 bits))
    val outCand     = Reg(Stage5Candidate())
    outCand.payload112 init 0; outCand.df init 0; outCand.errBits init 0; outCand.icaoHit init False
    outCand.shiftAmbig init False; outCand.toaUq48_16 init 0; outCand.freqNormQ1_31 init 0; outCand.cn0DbHzQ8_8 init 0
  }

  // Default memory port controls (muxed cleanly between Pass-2 streaming and Post-Pass-2 FSM)
  val postRdEn   = False
  val postRdAddr = U(0, 11 bits)

  mMem.io.wrEn   := io.mfValid && !clearAll
  mMem.io.wrAddr := io.mfIdx
  mMem.io.wrData := io.mfM

  val pass2RdEn   = io.mfValid && (io.mfIdx >= U(896, 11 bits))
  val pass2RdAddr = (io.mfIdx - U(896, 11 bits))
  mMem.io.rdEn   := Mux(pass2RdEn, True, postRdEn)
  mMem.io.rdAddr := Mux(pass2RdEn, pass2RdAddr, postRdAddr)

  val icaoRdEn   = False
  val icaoRdAddr = U(0, icaoSetW bits)
  val icaoWrEn   = False
  val icaoWrAddr = U(0, icaoSetW bits)
  val icaoWrData = B(0, 36 bits)

  icaoCacheMem.io.rdEn   := icaoRdEn
  icaoCacheMem.io.rdAddr := icaoRdAddr
  icaoCacheMem.io.wrEn   := Mux(!icaoInitDone, True, icaoWrEn)
  icaoCacheMem.io.wrAddr := Mux(!icaoInitDone, icaoClearIdx, icaoWrAddr)
  icaoCacheMem.io.wrData := Mux(!icaoInitDone, B(0, 36 bits), icaoWrData)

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

  // Post-Pass-2 State Machine
  val postFsm = new StateMachine {
    val sIdle          = new State with EntryPoint
    val sNextCand      = new State
    val sSoftGate      = new State
    val sIcaoRead      = new State
    val sIcaoWait1     = new State
    val sIcaoCheck     = new State
    val sCorrRun       = new State
    val sCorrDrain1    = new State
    val sCorrDrain2    = new State
    val sCorrFinish    = new State
    val sToaSetup      = new State
    val sToaWait       = new State
    val sDupCheck      = new State
    val sIcaoUpdRead   = new State
    val sIcaoUpdWait1  = new State
    val sIcaoUpdWrite  = new State
    val sEmit          = new State

    sIdle.whenIsActive {
      when(p2DonePipe(4) && (candQueueCount > 0)) {
        postBoot.qIdx       := 0
        postBoot.hasWinner  := False
        postBoot.shiftAmbig := False
        goto(sNextCand)
      }
    }

    sNextCand.whenIsActive {
      when(postBoot.qIdx >= candQueueCount) {
        when(postBoot.hasWinner) {
          // Compute R(winTau - 1) then R(winTau + 1)
          postBoot.corrMode    := U(1, 2 bits)
          postBoot.corrBaseTau := (postBoot.winCand.tau - U(1, 9 bits))
          postBoot.corrBitIdx  := 0
          postBoot.corrAcc     := 0
          goto(sCorrRun)
        } otherwise {
          goto(sIdle)
        }
      } otherwise {
        val c = candQueue.entries(postBoot.qIdx(3 downto 0))
        postBoot.curCand := c
        postBoot.qIdx    := postBoot.qIdx + 1
        when((c.errBits === U(2, 2 bits)) && io.csr.enableSoftGate) {
          postBoot.sgStep   := 0
          postBoot.sgThresh := 0
          goto(sSoftGate)
        } otherwise {
          goto(sIcaoRead)
        }
      }
    }

    // Soft-magnitude gate (8 cycles: computes softGateCoeff * (sumLlr >> 7) + reads pos1 & pos2 LLRs)
    sSoftGate.whenIsActive {
      val step       = postBoot.sgStep
      val meanApprox = (postBoot.curCand.sumLlr >> 7).resize(16 bits)
      // 0-DSP 8-cycle shift-add multiply: softGateCoeff(8b) * meanApprox(16b)
      when(step < U(8, 4 bits)) {
        val bitIdx = step(2 downto 0)
        when(io.csr.softGateCoeff(bitIdx)) {
          postBoot.sgThresh := postBoot.sgThresh + (meanApprox.resize(24 bits) |<< bitIdx)
        }
      }
      // Overlap 2 mMem reads at step 0 (pos1) and step 1 (pos2) -> rdData valid at step 2 and step 3!
      when(step === U(0, 4 bits)) {
        postRdEn   := True
        postRdAddr := (postBoot.curCand.tau.resize(11 bits) + (postBoot.curCand.pos1.resize(11 bits) |<< 3))
      } elsewhen (step === U(1, 4 bits)) {
        postRdEn   := True
        postRdAddr := (postBoot.curCand.tau.resize(11 bits) + (postBoot.curCand.pos2.resize(11 bits) |<< 3))
      }
      when(step === U(2, 4 bits)) {
        postBoot.sgLlr1 := FixedPointOps.satUnsigned((mMem.io.rdData.abs >> 4), 16)
      } elsewhen (step === U(3, 4 bits)) {
        postBoot.sgLlr2 := FixedPointOps.satUnsigned((mMem.io.rdData.abs >> 4), 16)
      }

      when(step === U(8, 4 bits)) {
        val l1x128 = (postBoot.sgLlr1.resize(24 bits) |<< 7)
        val l2x128 = (postBoot.sgLlr2.resize(24 bits) |<< 7)
        when((l1x128 >= postBoot.sgThresh) || (l2x128 >= postBoot.sgThresh)) {
          goto(sNextCand) // Rejected by soft gate!
        } otherwise {
          goto(sIcaoRead)
        }
      } otherwise {
        postBoot.sgStep := step + 1
      }
    }

    sIcaoRead.whenIsActive {
      when(io.csr.enableIcaoCache && icaoInitDone) {
        icaoRdEn   := True
        icaoRdAddr := postBoot.curCand.icao(icaoSetW - 1 downto 0).asUInt
        goto(sIcaoWait1)
      } otherwise {
        postBoot.curIcaoHit  := False
        postBoot.corrMode    := U(0, 2 bits)
        postBoot.corrBaseTau := postBoot.curCand.tau
        postBoot.corrBitIdx  := 0
        postBoot.corrAcc     := 0
        goto(sCorrRun)
      }
    }

    sIcaoWait1.whenIsActive {
      goto(sIcaoCheck)
    }

    sIcaoCheck.whenIsActive {
      val raw  = icaoCacheMem.io.rdData
      val tag  = postBoot.curCand.icao(23 downto icaoSetW)
      val hit0 = raw(15) && (raw(14 downto 0) === tag)
      val hit1 = raw(31) && (raw(30 downto 16) === tag)
      val hit  = hit0 || hit1
      postBoot.curIcaoHit := hit

      val reject2Bit = (postBoot.curCand.errBits >= U(2, 2 bits)) && io.csr.requireIcaoHit2Bit && !hit
      when(reject2Bit) {
        goto(sNextCand)
      } otherwise {
        postBoot.corrMode    := U(0, 2 bits)
        postBoot.corrBaseTau := postBoot.curCand.tau
        postBoot.corrBitIdx  := 0
        postBoot.corrAcc     := 0
        goto(sCorrRun)
      }
    }

    // 112-bit 0-mult coherent correlation engine (2-cycle mMem read pipeline)
    sCorrRun.whenIsActive {
      val i = postBoot.corrBitIdx
      postRdEn   := True
      postRdAddr := (postBoot.corrBaseTau.resize(11 bits) + (i.resize(11 bits) |<< 3))

      val activePay = Mux(postBoot.corrMode === U(0, 2 bits), postBoot.curCand.payload112, postBoot.winCand.payload112)
      when(i >= U(2, 7 bits)) {
        val accBit = activePay(U(111, 7 bits) - (i - U(2, 7 bits)))
        val mExt   = mMem.io.rdData.resize(28 bits)
        postBoot.corrAcc := postBoot.corrAcc + Mux(accBit, mExt, -mExt)
      }

      when(i === U(111, 7 bits)) {
        goto(sCorrDrain1)
      } otherwise {
        postBoot.corrBitIdx := i + 1
      }
    }

    sCorrDrain1.whenIsActive {
      val activePay = Mux(postBoot.corrMode === U(0, 2 bits), postBoot.curCand.payload112, postBoot.winCand.payload112)
      val accBit    = activePay(1) // bit pos 110 -> bit index 1
      val mExt      = mMem.io.rdData.resize(28 bits)
      postBoot.corrAcc := postBoot.corrAcc + Mux(accBit, mExt, -mExt)
      goto(sCorrDrain2)
    }

    sCorrDrain2.whenIsActive {
      val activePay = Mux(postBoot.corrMode === U(0, 2 bits), postBoot.curCand.payload112, postBoot.winCand.payload112)
      val accBit    = activePay(0) // bit pos 111 -> bit index 0
      val mExt      = mMem.io.rdData.resize(28 bits)
      postBoot.corrAcc := postBoot.corrAcc + Mux(accBit, mExt, -mExt)
      goto(sCorrFinish)
    }

    sCorrFinish.whenIsActive {
      switch(postBoot.corrMode) {
        is(U(0, 2 bits)) {
          when(postBoot.corrAcc > 0) {
            when(postBoot.hasWinner && (postBoot.winCand.payload112 =/= postBoot.curCand.payload112)) {
              postBoot.shiftAmbig := True
            }
            val better = !postBoot.hasWinner ||
              (postBoot.curCand.errBits < postBoot.winCand.errBits) ||
              ((postBoot.curCand.errBits === postBoot.winCand.errBits) && (postBoot.corrAcc > postBoot.winR0))
            when(better) {
              postBoot.hasWinner  := True
              postBoot.winCand    := postBoot.curCand
              postBoot.winIcaoHit := postBoot.curIcaoHit
              postBoot.winR0      := postBoot.corrAcc
            }
          }
          goto(sNextCand)
        }
        is(U(1, 2 bits)) {
          postBoot.winRm       := postBoot.corrAcc
          postBoot.corrMode    := U(2, 2 bits)
          postBoot.corrBaseTau := (postBoot.winCand.tau + U(1, 9 bits))
          postBoot.corrBitIdx  := 0
          postBoot.corrAcc     := 0
          goto(sCorrRun)
        }
        default {
          postBoot.winRp := postBoot.corrAcc
          goto(sToaSetup)
        }
      }
    }

    // Parabolic subsample TOA: delta_toa = (rM - rP) / (2*(rM - 2*r0 + rP)), clamped [-0.5, +0.5]
    sToaSetup.whenIsActive {
      val numS   = postBoot.winRm.resize(31 bits) - postBoot.winRp.resize(31 bits)
      val denRaw = postBoot.winRm.resize(31 bits) - (postBoot.winR0.resize(31 bits) |<< 1) + postBoot.winRp.resize(31 bits)
      val denS   = (denRaw |<< 1)
      val toaI   = stBoot.jobDisp.startSampleCnt + postBoot.winCand.tau.resize(48 bits)
      postBoot.toaInt := toaI

      when(denS >= 0) {
        postBoot.outCand.toaUq48_16 := (toaI.resize(64 bits) |<< 16)
        goto(sDupCheck)
      } otherwise {
        postBoot.toaNeg := (numS >= 0) // denS < 0 => delta > 0 iff numS < 0
        toaDiv.io.start := True
        toaDiv.io.num   := numS.abs.resize(31 bits)
        toaDiv.io.den   := (-denS).asUInt.resize(31 bits)
        goto(sToaWait)
      }
    }

    sToaWait.whenIsActive {
      when(toaDiv.io.done) {
        val rawQ16 = Mux(toaDiv.io.quot > U(32768, 16 bits), U(32768, 16 bits), toaDiv.io.quot)
        val base64 = (postBoot.toaInt.resize(64 bits) |<< 16)
        val delta64 = rawQ16.resize(64 bits)
        val toaFinal = Mux(
          postBoot.toaNeg,
          Mux(base64 > delta64, base64 - delta64, U(0, 64 bits)),
          base64 + delta64,
        )
        postBoot.outCand.toaUq48_16 := toaFinal
        goto(sDupCheck)
      }
    }

    // Duplicate suppression + C/N0 + frequency restoration
    sDupCheck.whenIsActive {
      val toaCur48 = postBoot.toaInt
      val payCur   = postBoot.winCand.payload112
      val winLen   = io.csr.dupSuppressSamples.resize(48 bits)
      val dupHits  = Vec(Bool(), 8)
      for (i <- 0 until 8) {
        val dt = Mux(toaCur48 >= dupBoot.toa(i), toaCur48 - dupBoot.toa(i), dupBoot.toa(i) - toaCur48)
        dupHits(i) := dupValid(i) && (dt <= winLen) && ((dupBoot.pay(i) === payCur) || (dt <= U(128, 48 bits)))
      }

      when(dupHits.asBits.orR) {
        goto(sIdle) // Suppress shift/multi-trigger duplicate!
      } otherwise {
        // Record emission in circular duplicate table
        dupValid(dupWrPtr)    := True
        dupBoot.toa(dupWrPtr) := toaCur48
        dupBoot.pay(dupWrPtr) := payCur
        dupWrPtr              := dupWrPtr + 1

        // Compute C_avg/N0 in signed Q8.8 (0 DSPs: 2 * pwl_log2(|S_dc|) - log2_nf)
        val sAbs      = Mux(postBoot.winCand.sdc === 0, U(1, 28 bits), postBoot.winCand.sdc.abs)
        val log2S     = FixedPointOps.pwlLog2Q8_8(sAbs)
        val log2Diff  = FixedPointOps.satSigned((log2S.resize(17 bits) |<< 1) - stBoot.jobDisp.log2NfQ8_8.resize(17 bits), 16)
        val snrDb     = FixedPointOps.log2ToDbQ8_8(log2Diff)
        val cn0Q8_8   = FixedPointOps.satSigned(snrDb.resize(17 bits) + S(cfg.cn0CalQ8_8, 17 bits), 16)
        val freqOut   = FixedPointOps.satSigned(stBoot.jobDisp.freqNormQ1_31.resize(33 bits) + io.csr.loOffsetQ1_31.resize(33 bits), 32)

        postBoot.outCand.payload112    := payCur
        postBoot.outCand.df            := postBoot.winCand.df
        postBoot.outCand.errBits       := postBoot.winCand.errBits
        postBoot.outCand.icaoHit       := postBoot.winIcaoHit
        postBoot.outCand.shiftAmbig    := postBoot.shiftAmbig
        postBoot.outCand.freqNormQ1_31 := freqOut
        postBoot.outCand.cn0DbHzQ8_8   := cn0Q8_8

        when(io.csr.enableIcaoCache && icaoInitDone && (postBoot.winCand.errBits <= U(1, 2 bits))) {
          goto(sIcaoUpdRead)
        } otherwise {
          goto(sEmit)
        }
      }
    }

    sIcaoUpdRead.whenIsActive {
      icaoRdEn   := True
      icaoRdAddr := postBoot.winCand.icao(icaoSetW - 1 downto 0).asUInt
      goto(sIcaoUpdWait1)
    }

    sIcaoUpdWait1.whenIsActive {
      goto(sIcaoUpdWrite)
    }

    sIcaoUpdWrite.whenIsActive {
      val raw   = icaoCacheMem.io.rdData
      val tag   = postBoot.winCand.icao(23 downto icaoSetW)
      val w0    = raw(15 downto 0)
      val w1    = raw(31 downto 16)
      val plru  = raw(32)
      val hit0  = raw(15) && (raw(14 downto 0) === tag)
      val hit1  = raw(31) && (raw(30 downto 16) === tag)
      val newE  = True ## tag

      val nextW0   = Bits(16 bits)
      val nextW1   = Bits(16 bits)
      val nextPlru = Bool()
      when(hit0) {
        nextW0 := w0; nextW1 := w1; nextPlru := True
      } elsewhen (hit1) {
        nextW0 := w0; nextW1 := w1; nextPlru := False
      } elsewhen (!plru) {
        nextW0 := newE; nextW1 := w1; nextPlru := True
      } otherwise {
        nextW0 := w0; nextW1 := newE; nextPlru := False
      }

      icaoWrEn   := True
      icaoWrAddr := postBoot.winCand.icao(icaoSetW - 1 downto 0).asUInt
      icaoWrData := B(0, 3 bits) ## nextPlru ## nextW1 ## nextW0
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

  io.busy := !postFsm.isActive(postFsm.sIdle) || p2DonePipe.orR || sValD1 || sValD2 || corrValD1 || corrValD2
}
