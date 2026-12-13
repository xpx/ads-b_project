package adsb.core

import adsb.dsp._
import spinal.core._
import spinal.lib._

/** Single Radix-2 SDF delay-feedback butterfly stage (zero-bubble streaming).
  *
  * Exact hardware match to `bf2_stage` in sim/golden_model/stage1_fft.py:
  * - Delay line is strictly RESET-FREE (distributed LUTRAM for delay >= 32, shift regs for <= 16).
  * - Output valid is delayed by exactly `delay + 1` cycles (1 cycle output reg).
  */
class SdfBf2Stage(
    val delay: Int,
    val scaleDiv2: Boolean,
    val negJQuarter: Boolean = false,
) extends Component {
  require(isPow2(delay) && delay >= 1 && delay <= 64)
  val stageBit = log2Up(delay) // 6 for 64, 5 for 32, ..., 0 for 1

  val io = new Bundle {
    val softReset = in Bool ()
    val inValid   = in Bool ()
    val inData    = in(ComplexSInt(18))
    val outValid  = out Bool ()
    val outData   = out(ComplexSInt(18))
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // Minimal sync control: 7-bit phase counter + drain counter
  val cntReg     = RegInit(U(0, 7 bits))
  val drainCnt   = RegInit(U(0, log2Up(delay + 1) bits))
  val drainAct   = RegInit(False)
  val outValPipe = RegInit(U(0, delay + 1 bits))

  val stepEn = io.inValid || drainAct

  when(io.softReset) {
    cntReg     := 0
    drainCnt   := 0
    drainAct   := False
    outValPipe := 0
  } otherwise {
    outValPipe := (outValPipe(delay - 1 downto 0) ## io.inValid).asUInt
    when(io.inValid) {
      cntReg   := cntReg + 1
      drainAct := True
      drainCnt := U(delay - 1, log2Up(delay + 1) bits)
    } elsewhen (drainAct) {
      when(drainCnt === 0) {
        drainAct := False
        cntReg   := 0
      } otherwise {
        cntReg   := cntReg + 1
        drainCnt := drainCnt - 1
      }
    }
  }

  val isButterfly = cntReg(stageBit)
  val applyNegJ   = Bool(negJQuarter) && (if (stageBit < 6) cntReg(stageBit + 1) else False)

  // Reset-free shift-register / distributed-RAM delay line of exact depth `delay`
  val srIn  = ComplexSInt(18)
  val srOut = ComplexSInt(18)

  if (delay == 1) {
    val r = Reg(ComplexSInt(18))
    when(stepEn) { r := srIn }
    srOut := r
  } else if (delay <= 16) {
    val chain = Vec(Reg(ComplexSInt(18)), delay)
    when(stepEn) {
      chain(0) := srIn
      for (i <- 1 until delay) chain(i) := chain(i - 1)
    }
    srOut := chain(delay - 1)
  } else {
    // delay == 32 or 64: circular distributed RAM (0 BRAM, 0 reset)
    val addrW = log2Up(delay)
    val ptrArea = new ClockingArea(bootCd) {
      val ptr = RegInit(U(0, addrW bits))
      when(stepEn) { ptr := ptr + 1 }
    }
    val rdAddr = (ptrArea.ptr + 1).resize(addrW bits)
    val mem    = Mem(Bits(36 bits), delay)
    mem.addAttribute("ram_style", "distributed")
    mem.addAttribute("ramstyle", "MLAB")
    mem.write(
      address = ptrArea.ptr,
      data = srIn.re.asBits ## srIn.im.asBits,
      enable = stepEn,
    )
    val rdBits = mem.readSync(
      address = rdAddr,
      enable = stepEn,
      readUnderWrite = dontCare,
    )
    srOut.re := rdBits(35 downto 18).asSInt
    srOut.im := rdBits(17 downto 0).asSInt
  }

  // Butterfly arithmetic (exact match to sdf_fft_128_scalar)
  val br = Mux(applyNegJ, io.inData.im, io.inData.re)
  val bi = Mux(applyNegJ, -io.inData.re, io.inData.im)

  val sumReRaw = srOut.re.resize(19 bits) + br.resize(19 bits)
  val sumImRaw = srOut.im.resize(19 bits) + bi.resize(19 bits)
  val difReRaw = srOut.re.resize(19 bits) - br.resize(19 bits)
  val difImRaw = srOut.im.resize(19 bits) - bi.resize(19 bits)

  def postScale(v: SInt): SInt =
    if (scaleDiv2) FixedPointOps.satSigned(FixedPointOps.roundConvergentShift(v, 1), 18)
    else FixedPointOps.satSigned(v, 18)

  val bfSum = ComplexSInt(18)
  bfSum.re := postScale(sumReRaw)
  bfSum.im := postScale(sumImRaw)

  val bfDif = ComplexSInt(18)
  bfDif.re := postScale(difReRaw)
  bfDif.im := postScale(difImRaw)

  when(isButterfly) {
    srIn := bfDif
  } otherwise {
    srIn := io.inData
  }

  // Strictly reset-free output datapath register
  val outDataReg = Reg(ComplexSInt(18))
  when(stepEn) {
    outDataReg := Mux(isButterfly, bfSum, srOut)
  }

  io.outValid := outValPipe(delay)
  io.outData  := outDataReg
}

/** 128-point Radix-2^2 DIF SDF FFT (3x R2^2 pairs + trailing R2).
  *
  * Uses exactly 8 signed <=18x18 DSPs (4 for W_128, 4 for W_32) + 0-DSP W_8 CSD shift-add.
  * Zero-bubble back-to-back streaming across all 14 passes per hop.
  * Fixed latency = 147 clock cycles.
  */
class Stage1SdfFft128 extends Component {
  val io = new Bundle {
    val softReset = in Bool ()
    val inValid   = in Bool ()
    val inData    = in(ComplexSInt(18))
    val outValid  = out Bool ()
    val outData   = out(ComplexSInt(18))
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  def makeTwiddleStage(nStage: Int, validIn: Bool, dataIn: ComplexSInt): (Bool, ComplexSInt) = {
    val idxW         = log2Up(nStage)
    val (twRe, twIm) = RomGenerator.sdfTwiddleRom(nStage)
    // Small 32/128-entry LUT ROMs (no fragile SpinalHDL .bin $readmemb files!)
    val romRe        = Vec(twRe.map(v => S(v, 18 bits)))
    val romIm        = Vec(twIm.map(v => S(v, 18 bits)))

    val cnt = RegInit(U(0, idxW bits))
    when(io.softReset) {
      cnt := 0
    } elsewhen (validIn) {
      cnt := cnt + 1
    }

    // 1-cycle registered LUT lookup aligned with 1-cycle data delay (reset-free)
    val twR     = RegNextWhen(romRe(cnt), validIn)
    val twI     = RegNextWhen(romIm(cnt), validIn)
    val dataD1  = RegNext(dataIn)
    val cmul    = new ComplexMul18(18, 18, shift = 17, outBits = 18)
    cmul.io.a    := dataD1
    cmul.io.b.re := twR
    cmul.io.b.im := twI

    // Latency = 1 (ROM) + 4 (ComplexMul18) = 5 cycles
    val vPipe = RegInit(U(0, 5 bits))
    when(io.softReset) { vPipe := 0 } otherwise { vPipe := (vPipe(3 downto 0) ## validIn).asUInt }
    (vPipe(4), cmul.io.res)
  }

  // Pair 0 (N = 128): BF2I(64, no /2) -> BF2II(32, -j, /2) -> W_128
  val bf64 = new SdfBf2Stage(64, scaleDiv2 = false, negJQuarter = false)
  bf64.io.softReset := io.softReset
  bf64.io.inValid   := io.inValid
  bf64.io.inData    := io.inData

  val bf32 = new SdfBf2Stage(32, scaleDiv2 = true, negJQuarter = true)
  bf32.io.softReset := io.softReset
  bf32.io.inValid   := bf64.io.outValid
  bf32.io.inData    := bf64.io.outData

  val (vW128, dW128) = makeTwiddleStage(128, bf32.io.outValid, bf32.io.outData)

  // Pair 1 (N = 32): BF2I(16, /2) -> BF2II(8, -j, /2) -> W_32
  val bf16 = new SdfBf2Stage(16, scaleDiv2 = true, negJQuarter = false)
  bf16.io.softReset := io.softReset
  bf16.io.inValid   := vW128
  bf16.io.inData    := dW128

  val bf8 = new SdfBf2Stage(8, scaleDiv2 = true, negJQuarter = true)
  bf8.io.softReset := io.softReset
  bf8.io.inValid   := bf16.io.outValid
  bf8.io.inData    := bf16.io.outData

  val (vW32, dW32) = makeTwiddleStage(32, bf8.io.outValid, bf8.io.outData)

  // Pair 2 (N = 8): BF2I(4, /2) -> BF2II(2, -j, /2) -> W_8 (0-DSP CSD)
  val bf4 = new SdfBf2Stage(4, scaleDiv2 = true, negJQuarter = false)
  bf4.io.softReset := io.softReset
  bf4.io.inValid   := vW32
  bf4.io.inData    := dW32

  val bf2 = new SdfBf2Stage(2, scaleDiv2 = true, negJQuarter = true)
  bf2.io.softReset := io.softReset
  bf2.io.inValid   := bf4.io.outValid
  bf2.io.inData    := bf4.io.outData

  val w8Cnt = RegInit(U(0, 3 bits))
  when(io.softReset) {
    w8Cnt := 0
  } elsewhen (bf2.io.outValid) {
    w8Cnt := w8Cnt + 1
  }

  val csdRe = new CsdMulInvSqrt2(18)
  val csdIm = new CsdMulInvSqrt2(18)
  csdRe.io.x := bf2.io.outData.re
  csdIm.io.x := bf2.io.outData.im

  val w8DataD2 = RegNext(RegNext(bf2.io.outData))
  val w8KD2    = new ClockingArea(bootCd) { val k = RegNext(RegNext(w8Cnt, init = U(0, 3 bits)), init = U(0, 3 bits)) }.k

  val w8Out = Reg(ComplexSInt(18))
  val rs    = csdRe.io.res.resize(19 bits)
  val imS   = csdIm.io.res.resize(19 bits)
  switch(w8KD2) {
    is(U(3, 3 bits)) {
      w8Out.re := w8DataD2.im
      w8Out.im := -w8DataD2.re
    }
    is(U(5, 3 bits)) {
      w8Out.re := FixedPointOps.satSigned(rs + imS, 18)
      w8Out.im := FixedPointOps.satSigned(imS - rs, 18)
    }
    is(U(7, 3 bits)) {
      w8Out.re := FixedPointOps.satSigned(imS - rs, 18)
      w8Out.im := FixedPointOps.satSigned(-rs - imS, 18)
    }
    default {
      w8Out := w8DataD2
    }
  }
  val vW8Pipe = RegInit(U(0, 3 bits))
  when(io.softReset) { vW8Pipe := 0 } otherwise { vW8Pipe := (vW8Pipe(1 downto 0) ## bf2.io.outValid).asUInt }

  // Trailing Radix-2 (N = 2): BF2(1, /2)
  val bf1 = new SdfBf2Stage(1, scaleDiv2 = true, negJQuarter = false)
  bf1.io.softReset := io.softReset
  bf1.io.inValid   := vW8Pipe(2)
  bf1.io.inData    := w8Out

  io.outValid := bf1.io.outValid
  io.outData  := bf1.io.outData
}

/** Stage 1: Continuous 896-Point Overlapped FFT Front-End (2x Sub-Bin, 1,792 Natural Bins).
  *
  * Sub-blocks:
  * 1. Ping-Pong Input Buffer (256 x 32-bit SDP BRAM) -> 14x zero-bubble 128-sample passes
  * 2. Pre-Twiddle Generator (512 x 18-bit TDP quarter-wave ROM + ComplexMul18 = 4 DSPs)
  * 3. 128-pt Radix-2^2 DIF SDF FFT (8 DSPs + W_8 CSD)
  * 4. 8-Bank 2048 x 36-bit Natural-Order Ring (16 BRAM36 / 32 EBR18) + 7-Tap Conj/Anti-Conj Combine (12 DSPs)
  */
class Stage1OverlappedFft(val cfg: AdsbRxConfig) extends Component {
  val io = new Bundle {
    val softReset   = in Bool ()
    val inIq        = slave Stream (ComplexSInt(16))
    val outValid    = out Bool ()
    val outBinK     = out UInt (11 bits)
    val outWinStart = out UInt (48 bits)
    val outMagRe    = out SInt (18 bits)
    val outMagIm    = out SInt (18 bits)
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // =========================================================================
  // 1. Ping-Pong Input Buffer (256 x 32-bit SDP BRAM)
  // =========================================================================
  val pingPongMem = new SdpBram(Bits(32 bits), 256)

  val wrBank      = RegInit(False)
  val wrIdx       = RegInit(U(0, 7 bits))
  val hopBusy     = RegInit(False)
  val rdActive    = RegInit(False)
  val hopIdx      = RegInit(U(0, 41 bits)) // hop counter (winStart = (hopIdx - 7) << 7 -> 48b)
  val hopStartPl  = RegInit(False)
  val wrHopDone   = Bool()

  val ppBoot = new ClockingArea(bootCd) {
    val rdBank = RegInit(False)
    val rdP    = RegInit(U(0, 4 bits)) // 0..13
    val rdN    = RegInit(U(0, 7 bits)) // 0..127
    val curWrBankIdx = RegInit(U(0, 3 bits)) // hopIdx % 8 latched for active hop
  }

  // Keep inIq.ready == True 100% of the time at 8 Msps / 128 MHz (backpressures only if burst > 2048 cyc/hop)
  io.inIq.ready := !(hopBusy && (wrIdx === U(127, 7 bits)))

  pingPongMem.io.wrEn   := io.inIq.fire && !io.softReset
  pingPongMem.io.wrAddr := (wrBank ## wrIdx).asUInt
  pingPongMem.io.wrData := io.inIq.payload.re.asBits ## io.inIq.payload.im.asBits

  pingPongMem.io.rdEn   := rdActive
  pingPongMem.io.rdAddr := (ppBoot.rdBank ## ppBoot.rdN).asUInt

  hopStartPl := False
  when(io.softReset) {
    wrBank   := False
    wrIdx    := 0
    hopBusy  := False
    rdActive := False
    hopIdx   := 0
  } otherwise {
    when(wrHopDone) {
      hopBusy := False
    }
    when(io.inIq.fire) {
      when(wrIdx === U(127, 7 bits)) {
        wrIdx               := 0
        wrBank              := !wrBank
        ppBoot.rdBank       := wrBank
        ppBoot.rdP          := 0
        ppBoot.rdN          := 0
        ppBoot.curWrBankIdx := hopIdx(2 downto 0)
        hopIdx              := hopIdx + 1
        hopBusy             := True
        rdActive            := True
        hopStartPl          := True
      } otherwise {
        wrIdx := wrIdx + 1
      }
    }
    when(rdActive) {
      when(ppBoot.rdN === U(127, 7 bits)) {
        ppBoot.rdN := 0
        when(ppBoot.rdP === U(13, 4 bits)) {
          ppBoot.rdP := 0
          rdActive   := False
        } otherwise {
          ppBoot.rdP := ppBoot.rdP + 1
        }
      } otherwise {
        ppBoot.rdN := ppBoot.rdN + 1
      }
    }
  }

  // Align Ping-Pong 2-cycle BRAM read latency
  val ppValD1 = RegInit(False)
  val ppValD2 = RegInit(False)
  when(io.softReset) {
    ppValD1 := False; ppValD2 := False
  } otherwise {
    ppValD1 := rdActive; ppValD2 := ppValD1
  }
  val ppMeta = new ClockingArea(bootCd) {
    val pD1 = RegNext(ppBoot.rdP, init = U(0, 4 bits))
    val pD2 = RegNext(pD1, init = U(0, 4 bits))
    val nD1 = RegNext(ppBoot.rdN, init = U(0, 7 bits))
    val nD2 = RegNext(nD1, init = U(0, 7 bits))
  }
  val ppIq = ComplexSInt(16)
  ppIq.re := pingPongMem.io.rdData(31 downto 16).asSInt
  ppIq.im := pingPongMem.io.rdData(15 downto 0).asSInt

  // =========================================================================
  // 2. Pre-Twiddle Generator (512x18 TDP Quarter-Wave ROM + ComplexMul18)
  // =========================================================================
  val preRom = new RomTdpHexBlackBox(
    addrWidth = 9,
    dataWidth = 18,
    initFile = cfg.romPath("pretwiddle_qwave.hex"),
    depth = 512,
  )

  val ptBoot = new ClockingArea(bootCd) {
    val phiReg = RegInit(U(0, 11 bits))
  }
  val curPhi = Mux(ppMeta.nD2 === 0, U(0, 11 bits), ptBoot.phiReg)
  when(ppValD2) {
    val sum = curPhi.resize(12 bits) + ppMeta.pD2.resize(12 bits)
    ptBoot.phiReg := Mux(sum >= U(1792, 12 bits), (sum - U(1792, 12 bits)).resize(11 bits), sum.resize(11 bits))
  }

  // Quadrant & remainder mod 448 (3 small comparators, 0 dividers)
  val ptQuad = UInt(2 bits)
  val ptRem  = UInt(9 bits)
  when(curPhi < U(448, 11 bits)) {
    ptQuad := U(0, 2 bits); ptRem := curPhi(8 downto 0)
  } elsewhen (curPhi < U(896, 11 bits)) {
    ptQuad := U(1, 2 bits); ptRem := (curPhi - U(448, 11 bits)).resize(9 bits)
  } elsewhen (curPhi < U(1344, 11 bits)) {
    ptQuad := U(2, 2 bits); ptRem := (curPhi - U(896, 11 bits)).resize(9 bits)
  } otherwise {
    ptQuad := U(3, 2 bits); ptRem := (curPhi - U(1344, 11 bits)).resize(9 bits)
  }

  preRom.io.en_a   := ppValD2
  preRom.io.addr_a := ptRem
  preRom.io.en_b   := ppValD2
  preRom.io.addr_b := (U(448, 9 bits) - ptRem)

  // Hard DO_REG output register on quarter-wave ROM (2-cycle total ROM read latency)
  val romR    = RegNext(preRom.io.dout_a.asSInt)
  val romComp = RegNext(preRom.io.dout_b.asSInt)

  val ptQuadD2 = new ClockingArea(bootCd) {
    val q1 = RegNext(ptQuad, init = U(0, 2 bits))
    val q2 = RegNext(q1, init = U(0, 2 bits))
  }.q2
  val ptIqD2 = RegNext(RegNext(ppIq))
  val ptIqD3 = RegNext(ptIqD2)

  // Cycle 3: quadrant sign-flip
  val twPre = Reg(ComplexSInt(18))
  switch(ptQuadD2) {
    is(U(0, 2 bits)) { twPre.re := romR; twPre.im := -romComp }
    is(U(1, 2 bits)) { twPre.re := -romComp; twPre.im := -romR }
    is(U(2, 2 bits)) { twPre.re := -romR; twPre.im := romComp }
    is(U(3, 2 bits)) { twPre.re := romComp; twPre.im := romR }
  }

  // Cycles 4..7: 4-mult <=18x18 complex multiply (Q1.15 * Q1.17 >> 16 = Q2.16)
  val preMul = new ComplexMul18(16, 18, shift = 16, outBits = 18)
  preMul.io.a := ptIqD3
  preMul.io.b := twPre

  val ptValPipe = RegInit(U(0, 7 bits))
  when(io.softReset) { ptValPipe := 0 } otherwise { ptValPipe := (ptValPipe(5 downto 0) ## ppValD2).asUInt }

  // =========================================================================
  // 3. 128-pt Radix-2^2 DIF SDF FFT (Zero-Bubble 14x Streaming)
  // =========================================================================
  val sdf = new Stage1SdfFft128
  sdf.io.softReset := io.softReset
  sdf.io.inValid   := ptValPipe(6)
  sdf.io.inData    := preMul.io.res

  // =========================================================================
  // 4. 8-Bank 2048 x 36-bit Natural-Order Ring + 7-Tap Combine
  // =========================================================================
  val banks = Seq.fill(8)(new SdpBram(Bits(36 bits), 2048))

  // Write side: scatter bit-reversed q & pass p into natural address 14*bitrev7(q) + p
  val sdfWrP = RegInit(U(0, 4 bits))
  val sdfWrQ = RegInit(U(0, 7 bits))
  wrHopDone := False
  when(io.softReset) {
    sdfWrP := 0; sdfWrQ := 0
  } elsewhen (sdf.io.outValid) {
    when(sdfWrQ === U(127, 7 bits)) {
      sdfWrQ := 0
      when(sdfWrP === U(13, 4 bits)) {
        sdfWrP    := 0
        wrHopDone := True
      } otherwise {
        sdfWrP := sdfWrP + 1
      }
    } otherwise {
      sdfWrQ := sdfWrQ + 1
    }
  }

  val bitrevQ   = sdfWrQ.reversed
  val natWrAddr = (((bitrevQ.resize(11 bits) |<< 3) + (bitrevQ.resize(11 bits) |<< 2) + (bitrevQ.resize(11 bits) |<< 1)) + sdfWrP.resize(11 bits)).resize(11 bits)
  val sdfWrBits = sdf.io.outData.re.asBits ## sdf.io.outData.im.asBits

  // Read side: simultaneously stream rd_addr = 0..1791 across the other 7 banks (when hopIdx >= 8, i.e., old hopIdx >= 7)
  val combActive = RegInit(False)
  val combBoot = new ClockingArea(bootCd) {
    val rdAddr     = RegInit(U(0, 11 bits))
    val rdP        = RegInit(U(0, 4 bits)) // rdAddr mod 14
    val baseBank   = RegInit(U(0, 3 bits)) // (curWrBankIdx + 1) & 7 -> oldest tap b=0
    val winStart   = RegInit(U(0, 48 bits))
  }

  when(io.softReset) {
    combActive := False
  } otherwise {
    // Note: hopIdx was already incremented on the cycle BEFORE hopStartPl rises!
    // So when hopStartPl is True, hopIdx == m + 1; valid 7 completed banks exist when m >= 7 <=> hopIdx >= 8.
    when(hopStartPl && (hopIdx >= U(8, 41 bits))) {
      combActive        := True
      combBoot.rdAddr   := 0
      combBoot.rdP      := 0
      combBoot.baseBank := (ppBoot.curWrBankIdx + U(1, 3 bits))
      combBoot.winStart := ((hopIdx - U(8, 41 bits)).resize(48 bits) |<< 7)
    } elsewhen (combActive) {
      when(combBoot.rdAddr === U(1791, 11 bits)) {
        combActive      := False
        combBoot.rdAddr := 0
        combBoot.rdP    := 0
      } otherwise {
        combBoot.rdAddr := combBoot.rdAddr + 1
        combBoot.rdP    := Mux(combBoot.rdP === U(13, 4 bits), U(0, 4 bits), combBoot.rdP + 1)
      }
    }
  }

  for (bIdx <- 0 until 8) {
    banks(bIdx).io.wrEn   := sdf.io.outValid && (ppBoot.curWrBankIdx === U(bIdx, 3 bits))
    banks(bIdx).io.wrAddr := natWrAddr
    banks(bIdx).io.wrData := sdfWrBits
    banks(bIdx).io.rdEn   := combActive
    banks(bIdx).io.rdAddr := combBoot.rdAddr
  }

  // Pipeline alignment for 2-cycle BRAM read -> 1-cycle 7-to-7 cyclic barrel rotator
  val bankVec = Vec(banks.map { bk =>
    val c = ComplexSInt(18)
    c.re := bk.io.rdData(35 downto 18).asSInt
    c.im := bk.io.rdData(17 downto 0).asSInt
    c
  })

  val cPipeBoot = new ClockingArea(bootCd) {
    val baseD1 = RegNext(combBoot.baseBank, init = U(0, 3 bits))
    val baseD2 = RegNext(baseD1, init = U(0, 3 bits))
    val pD1    = RegNext(combBoot.rdP, init = U(0, 4 bits))
    val pD2    = RegNext(pD1, init = U(0, 4 bits))
    val pD3    = RegNext(pD2, init = U(0, 4 bits))
    // Delay binK (0..1791) and winStart through 8 pipeline stages:
    // 2 (BRAM) + 1 (rotator) + 1 (pre-add) + 2 (DspMul18) + 1 (sum) + 1 (round/sat) = 8 cycles
    val kPipe = Vec(RegInit(U(0, 11 bits)), 8)
    kPipe(0) := combBoot.rdAddr
    for (i <- 1 until 8) kPipe(i) := kPipe(i - 1)
    val wsPipe = Vec(RegInit(U(0, 48 bits)), 8)
    wsPipe(0) := combBoot.winStart
    for (i <- 1 until 8) wsPipe(i) := wsPipe(i - 1)
  }

  val combValPipe = RegInit(U(0, 8 bits))
  when(io.softReset) { combValPipe := 0 } otherwise { combValPipe := (combValPipe(6 downto 0) ## combActive).asUInt }

  // Stage 3: Registered 7-to-7 cyclic barrel rotator (reset-free datapath)
  val taps = Vec(Reg(ComplexSInt(18)), 7)
  for (t <- 0 until 7) {
    val sel = (cPipeBoot.baseD2 + U(t, 3 bits)).resize(3 bits)
    taps(t) := bankVec(sel)
  }

  // Stage 4: Conjugate / anti-conjugate pre-adders (convergent >>> 1 -> strictly <=18-bit!)
  val (cMat, sMat) = RomGenerator.combineCoeffs
  val spNeg        = cPipeBoot.pD3(0) // odd p => s_p = -1

  val uRReg  = Vec(Reg(SInt(18 bits)), 3)
  val uIReg  = Vec(Reg(SInt(18 bits)), 3)
  val vRReg  = Vec(Reg(SInt(18 bits)), 3)
  val vIReg  = Vec(Reg(SInt(18 bits)), 3)
  val cTwReg = Vec(Reg(SInt(18 bits)), 3)
  val sTwReg = Vec(Reg(SInt(18 bits)), 3)

  for (bIdx <- 0 until 3) {
    val b    = bIdx + 1 // 1, 2, 3
    val aR   = taps(b).re
    val aI   = taps(b).im
    val cR   = taps(7 - b).re
    val cI   = taps(7 - b).im
    val spCr = Mux(spNeg, -cR, cR)
    val spCi = Mux(spNeg, -cI, cI)

    uRReg(bIdx) := FixedPointOps.roundConvergentShift(aR.resize(19 bits) + spCr.resize(19 bits), 1).resize(18 bits)
    uIReg(bIdx) := FixedPointOps.roundConvergentShift(aI.resize(19 bits) - spCi.resize(19 bits), 1).resize(18 bits)
    vRReg(bIdx) := FixedPointOps.roundConvergentShift(aI.resize(19 bits) + spCi.resize(19 bits), 1).resize(18 bits)
    vIReg(bIdx) := FixedPointOps.roundConvergentShift(spCr.resize(19 bits) - aR.resize(19 bits), 1).resize(18 bits)

    val cVec = Vec(cMat(bIdx).map(v => S(v, 18 bits)))
    val sVec = Vec(sMat(bIdx).map(v => S(v, 18 bits)))
    cTwReg(bIdx) := cVec(cPipeBoot.pD3)
    sTwReg(bIdx) := sVec(cPipeBoot.pD3)
  }

  // Delay tap(0) by 1 (pre-add) + 2 (DspMul18) = 3 cycles to align with multiplier products
  val z0D3 = RegNext(RegNext(RegNext(taps(0))))

  // Stages 5..6: 12x single-cycle <=18x18 DSP multipliers
  val mulUR = Seq.fill(3)(new DspMul18(18, 18))
  val mulUI = Seq.fill(3)(new DspMul18(18, 18))
  val mulVR = Seq.fill(3)(new DspMul18(18, 18))
  val mulVI = Seq.fill(3)(new DspMul18(18, 18))
  for (bIdx <- 0 until 3) {
    mulUR(bIdx).io.a := uRReg(bIdx); mulUR(bIdx).io.b := cTwReg(bIdx)
    mulUI(bIdx).io.a := uIReg(bIdx); mulUI(bIdx).io.b := sTwReg(bIdx)
    mulVR(bIdx).io.a := vRReg(bIdx); mulVR(bIdx).io.b := cTwReg(bIdx)
    mulVI(bIdx).io.a := vIReg(bIdx); mulVI(bIdx).io.b := sTwReg(bIdx)
  }

  // Stage 7: Exact 39-bit accumulation with z0 << 16
  val accReSum = (z0D3.re.resize(39 bits) |<< 16) +
    mulUR(0).io.p.resize(39 bits) + mulUI(0).io.p.resize(39 bits) +
    mulUR(1).io.p.resize(39 bits) + mulUI(1).io.p.resize(39 bits) +
    mulUR(2).io.p.resize(39 bits) + mulUI(2).io.p.resize(39 bits)
  val accImSum = (z0D3.im.resize(39 bits) |<< 16) +
    mulVR(0).io.p.resize(39 bits) + mulVI(0).io.p.resize(39 bits) +
    mulVR(1).io.p.resize(39 bits) + mulVI(1).io.p.resize(39 bits) +
    mulVR(2).io.p.resize(39 bits) + mulVI(2).io.p.resize(39 bits)

  val accReReg = RegNext(accReSum)
  val accImReg = RegNext(accImSum)

  // Stage 8: Q5.16 (21b) -> Q4.14 (18b) convergent round + symmetric saturation
  val combRe21 = FixedPointOps.satSigned(FixedPointOps.roundConvergentShift(accReReg, 16), 21)
  val combIm21 = FixedPointOps.satSigned(FixedPointOps.roundConvergentShift(accImReg, 16), 21)
  val magRe18  = RegNext(FixedPointOps.satSigned(FixedPointOps.roundConvergentShift(combRe21, cfg.combineMagShift), 18))
  val magIm18  = RegNext(FixedPointOps.satSigned(FixedPointOps.roundConvergentShift(combIm21, cfg.combineMagShift), 18))

  io.outValid    := combValPipe(7)
  io.outBinK     := cPipeBoot.kPipe(7)
  io.outWinStart := cPipeBoot.wsPipe(7)
  io.outMagRe    := magRe18
  io.outMagIm    := magIm18
}
