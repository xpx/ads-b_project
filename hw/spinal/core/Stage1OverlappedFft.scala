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
  val useRetimed    = (delay >= 2)
  val useRetimedBf1 = (delay == 1) && scaleDiv2
  val pipeDepth     = if (useRetimed || useRetimedBf1) delay + 2 else delay + 1
  val outValPipe    = RegInit(U(0, pipeDepth bits))

  val stepEn = io.inValid || drainAct

  when(io.softReset) {
    cntReg     := 0
    drainCnt   := 0
    drainAct   := False
    outValPipe := 0
  } otherwise {
    outValPipe := (outValPipe(pipeDepth - 2 downto 0) ## io.inValid).asUInt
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

  // Butterfly arithmetic (exact match to sdf_fft_128_scalar; avoids -in.re negation carry chain)
  val srOut = ComplexSInt(18)
  val br    = Mux(applyNegJ, io.inData.im, io.inData.re)

  val sumReRaw = srOut.re.resize(19 bits) + br.resize(19 bits)
  val difReRaw = srOut.re.resize(19 bits) - br.resize(19 bits)
  val sumImRaw = Mux(
    applyNegJ,
    srOut.im.resize(19 bits) - io.inData.re.resize(19 bits),
    srOut.im.resize(19 bits) + io.inData.im.resize(19 bits),
  )
  val difImRaw = Mux(
    applyNegJ,
    srOut.im.resize(19 bits) + io.inData.re.resize(19 bits),
    srOut.im.resize(19 bits) - io.inData.im.resize(19 bits),
  )

  def postScale(v: SInt): SInt =
    if (scaleDiv2) {
      // Exact 1-bit convergent half-to-even in 18 bits: compute isMin on v in PARALLEL with r18 carry (cuts 4 LUTs!)
      val inc   = (v(0) && v(1)).asUInt.resize(18 bits).intoSInt
      val r18   = v(18 downto 1) + inc
      // r18 == -131072 iff v(18)==1 and v(17:1)==0 (in which case v(1)==0 => inc==0)
      val isMin = v(18) && !v(17 downto 1).orR
      (r18(17 downto 1) ## (r18(0) || isMin)).asSInt
    } else {
      FixedPointOps.satSigned(v, 18)
    }

  val outDataReg = Reg(ComplexSInt(18))

  if (useRetimed) {
    // Retimed 1 + (delay - 1) split: Cycle 0 = add/sub reg, Cycle 1 = round/sat into (delay-1) SR.
    // Preserves exact loop delay = delay and splits 2 serial 19b carries across 2 cycles!
    val difRawReR = Reg(SInt(19 bits))
    val difRawImR = Reg(SInt(19 bits))
    val difPassR  = Reg(ComplexSInt(18))
    val difIsBfR  = Reg(Bool())
    val sumRawReR = Reg(SInt(19 bits))
    val sumRawImR = Reg(SInt(19 bits))
    val outPassR  = Reg(ComplexSInt(18))
    val outIsBfR  = Reg(Bool())

    when(stepEn) {
      difRawReR := difReRaw
      difRawImR := difImRaw
      difPassR  := io.inData
      difIsBfR  := isButterfly

      sumRawReR := sumReRaw
      sumRawImR := sumImRaw
      outPassR  := srOut
      outIsBfR  := isButterfly
    }

    val srStageIn = ComplexSInt(18)
    srStageIn.re := Mux(difIsBfR, postScale(difRawReR), difPassR.re)
    srStageIn.im := Mux(difIsBfR, postScale(difRawImR), difPassR.im)

    val remDelay = delay - 1
    if (remDelay == 1) {
      val r = Reg(ComplexSInt(18))
      when(stepEn) { r := srStageIn }
      srOut := r
    } else if (remDelay <= 16) {
      val chain = Vec(Reg(ComplexSInt(18)), remDelay)
      when(stepEn) {
        chain(0) := srStageIn
        for (i <- 1 until remDelay) chain(i) := chain(i - 1)
      }
      srOut := chain(remDelay - 1)
    } else {
      // delay == 32/64 -> remDelay == delay-1 in circular distributed RAM via parallel rdPtr (0 adder before LUTRAM!)
      val addrW = log2Up(delay)
      val ptrArea = new ClockingArea(bootCd) {
        val ptr   = RegInit(U(0, addrW bits))
        val rdPtr = RegInit(U(2, addrW bits))
        when(stepEn) {
          ptr   := ptr + 1
          rdPtr := rdPtr + 1
        }
      }
      val mem = Mem(Bits(36 bits), delay)
      mem.addAttribute("ram_style", "distributed")
      mem.addAttribute("ramstyle", "MLAB")
      mem.write(
        address = ptrArea.ptr,
        data = srStageIn.re.asBits ## srStageIn.im.asBits,
        enable = stepEn,
      )
      val rdBits = mem.readSync(
        address = ptrArea.rdPtr,
        enable = stepEn,
        readUnderWrite = dontCare,
      )
      srOut.re := rdBits(35 downto 18).asSInt
      srOut.im := rdBits(17 downto 0).asSInt
    }

    // Output stage (unconditional 1-cycle register so last drained sample emerges cleanly)
    outDataReg.re := Mux(outIsBfR, postScale(sumRawReR), outPassR.re)
    outDataReg.im := Mux(outIsBfR, postScale(sumRawImR), outPassR.im)
  } else if (useRetimedBf1) {
    // Retimed delay==1 (bf1): store raw 19-bit dif in difR and run postScale in trailing stage (1 carry/cycle!)
    val rPass    = Reg(ComplexSInt(18))
    val difRawRe = Reg(SInt(19 bits))
    val difRawIm = Reg(SInt(19 bits))
    val outRawRe = Reg(SInt(19 bits))
    val outRawIm = Reg(SInt(19 bits))

    srOut := rPass
    when(stepEn) {
      when(isButterfly) {
        outRawRe := sumReRaw
        outRawIm := sumImRaw
        difRawRe := difReRaw
        difRawIm := difImRaw
      } otherwise {
        rPass    := io.inData
        outRawRe := difRawRe
        outRawIm := difRawIm
      }
    }
    outDataReg.re := postScale(outRawRe)
    outDataReg.im := postScale(outRawIm)
  } else {
    // Non-retimed path (delay == 1 or scaleDiv2 == false where postScale has 0 carries)
    val srIn = ComplexSInt(18)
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

    when(stepEn) {
      outDataReg := Mux(isButterfly, bfSum, srOut)
    }
  }

  io.outValid := outValPipe(pipeDepth - 1)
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

    // Latency = 1 (ROM) + 5 (ComplexMul18) = 6 cycles
    val vPipe = RegInit(U(0, 6 bits))
    when(io.softReset) { vPipe := 0 } otherwise { vPipe := (vPipe(4 downto 0) ## validIn).asUInt }
    (vPipe(5), cmul.io.res)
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

  val w8DataD4 = RegNext(RegNext(RegNext(RegNext(bf2.io.outData))))
  val w8DataD5 = RegNext(w8DataD4)
  val w8KD5    = new ClockingArea(bootCd) {
    val k1 = RegNext(w8Cnt, init = U(0, 3 bits))
    val k2 = RegNext(k1, init = U(0, 3 bits))
    val k3 = RegNext(k2, init = U(0, 3 bits))
    val k4 = RegNext(k3, init = U(0, 3 bits))
    val k5 = RegNext(k4, init = U(0, 3 bits))
  }.k5

  // 2-stage W_8 add/sub -> satSigned+mux (cuts 11.08 ns Pass 10 Path 0 in half!)
  val rs      = csdRe.io.res.resize(19 bits)
  val imS     = csdIm.io.res.resize(19 bits)
  val w8SumD5 = RegNext(rs + imS)
  val w8DifD5 = RegNext(imS - rs)

  val w8Out = Reg(ComplexSInt(18))
  switch(w8KD5) {
    is(U(3, 3 bits)) {
      w8Out.re := w8DataD5.im
      w8Out.im := -w8DataD5.re
    }
    is(U(5, 3 bits)) {
      w8Out.re := FixedPointOps.satSigned(w8SumD5, 18)
      w8Out.im := FixedPointOps.satSigned(w8DifD5, 18)
    }
    is(U(7, 3 bits)) {
      w8Out.re := FixedPointOps.satSigned(w8DifD5, 18)
      w8Out.im := FixedPointOps.satSigned(-w8SumD5, 18)
    }
    default {
      w8Out := w8DataD5
    }
  }
  val vW8Pipe = RegInit(U(0, 6 bits))
  when(io.softReset) { vW8Pipe := 0 } otherwise { vW8Pipe := (vW8Pipe(4 downto 0) ## bf2.io.outValid).asUInt }

  // Trailing Radix-2 (N = 2): BF2(1, /2)
  val bf1 = new SdfBf2Stage(1, scaleDiv2 = true, negJQuarter = false)
  bf1.io.softReset := io.softReset
  bf1.io.inValid   := vW8Pipe(5)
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
  val hopGe8R     = RegInit(False)         // 1-bit FF for hopIdx >= 8 (eliminates 41-bit comparator on combBoot.rdP!)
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
    hopGe8R  := False
  } otherwise {
    when(hopIdx(3)) {
      hopGe8R := True
    }
    when(wrHopDone) {
      hopBusy := False
    }
    when(io.inIq.fire) {
      when(wrIdx === U(127, 7 bits)) {
        wrIdx               := 0
        wrBank              := !wrBank
        ppBoot.rdBank       := wrBank
        ppBoot.curWrBankIdx := hopIdx(2 downto 0)
        hopIdx              := hopIdx + 1
        hopBusy             := True
        hopStartPl          := True
      } otherwise {
        wrIdx := wrIdx + 1
      }
    }
    // Start ping-pong read 1 cycle later on registered hopStartPl (cuts io.inIq.fire off rdN/rdP/rdAddr!)
    when(hopStartPl) {
      ppBoot.rdP := 0
      ppBoot.rdN := 0
      rdActive   := True
    } elsewhen (rdActive) {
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
    val pD1     = RegNext(ppBoot.rdP, init = U(0, 4 bits))
    val pD2     = RegNext(pD1, init = U(0, 4 bits))
    val nZeroD1 = RegNext(ppBoot.rdN === 0, init = False)
    val nZeroD2 = RegNext(nZeroD1, init = False)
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
    val phiReg   = RegInit(U(0, 11 bits))
    val curPhiD3 = RegInit(U(0, 11 bits))
  }
  val curPhi = Mux(ppMeta.nZeroD2, U(0, 11 bits), ptBoot.phiReg)
  when(ppValD2) {
    val sum = curPhi.resize(12 bits) + ppMeta.pD2.resize(12 bits)
    ptBoot.phiReg := Mux(sum >= U(1792, 12 bits), (sum - U(1792, 12 bits)).resize(11 bits), sum.resize(11 bits))
  }
  ptBoot.curPhiD3 := curPhi

  // Quadrant & remainder mod 448 on registered curPhiD3 (cuts 8.62 ns path!)
  val ptQuad = UInt(2 bits)
  val ptRem  = UInt(9 bits)
  when(ptBoot.curPhiD3 < U(448, 11 bits)) {
    ptQuad := U(0, 2 bits); ptRem := ptBoot.curPhiD3(8 downto 0)
  } elsewhen (ptBoot.curPhiD3 < U(896, 11 bits)) {
    ptQuad := U(1, 2 bits); ptRem := (ptBoot.curPhiD3 - U(448, 11 bits)).resize(9 bits)
  } elsewhen (ptBoot.curPhiD3 < U(1344, 11 bits)) {
    ptQuad := U(2, 2 bits); ptRem := (ptBoot.curPhiD3 - U(896, 11 bits)).resize(9 bits)
  } otherwise {
    ptQuad := U(3, 2 bits); ptRem := (ptBoot.curPhiD3 - U(1344, 11 bits)).resize(9 bits)
  }

  // Pipeline pre-twiddle quadrant/rem & direct-registered ROM addresses
  val ptValD3 = RegInit(False)
  val ptValD4 = RegInit(False)
  val ptValD5 = RegInit(False)
  when(io.softReset) {
    ptValD3 := False; ptValD4 := False; ptValD5 := False
  } otherwise {
    ptValD3 := ppValD2; ptValD4 := ptValD3; ptValD5 := ptValD4
  }
  val ptAddrBoot = new ClockingArea(bootCd) {
    val remD4   = RegNext(ptRem, init = U(0, 9 bits))
    val quadD4  = RegNext(ptQuad, init = U(0, 2 bits))
    val addrAD5 = RegNext(remD4, init = U(0, 9 bits))
    val addrBD5 = RegNext((U(448, 9 bits) - remD4), init = U(0, 9 bits))
    val quadD5  = RegNext(quadD4, init = U(0, 2 bits))
    val quadD6  = RegNext(quadD5, init = U(0, 2 bits))
    val quadD7  = RegNext(quadD6, init = U(0, 2 bits))
  }

  preRom.io.en_a   := ptValD5
  preRom.io.addr_a := ptAddrBoot.addrAD5
  preRom.io.en_b   := ptValD5
  preRom.io.addr_b := ptAddrBoot.addrBD5

  // Hard DO_REG output register on quarter-wave ROM (2-cycle total ROM read latency)
  val romR    = RegNext(preRom.io.dout_a.asSInt)
  val romComp = RegNext(preRom.io.dout_b.asSInt)

  val ptIqD1 = RegNext(ppIq)
  val ptIqD2 = RegNext(ptIqD1)
  val ptIqD3 = RegNext(ptIqD2)
  val ptIqD4 = RegNext(ptIqD3)
  val ptIqD5 = RegNext(ptIqD4)
  val ptIqD6 = RegNext(ptIqD5)

  // Cycle 6: quadrant sign-flip
  val twPre = Reg(ComplexSInt(18))
  switch(ptAddrBoot.quadD7) {
    is(U(0, 2 bits)) { twPre.re := romR; twPre.im := -romComp }
    is(U(1, 2 bits)) { twPre.re := -romComp; twPre.im := -romR }
    is(U(2, 2 bits)) { twPre.re := -romR; twPre.im := romComp }
    is(U(3, 2 bits)) { twPre.re := romComp; twPre.im := romR }
  }

  // Cycles 7..11: 4-mult <=18x18 complex multiply (Q1.15 * Q1.17 >> 16 = Q2.16; 5-cycle latency)
  val preMul = new ComplexMul18(16, 18, shift = 16, outBits = 18)
  preMul.io.a := ptIqD6
  preMul.io.b := twPre

  val ptValPipe = RegInit(U(0, 11 bits))
  when(io.softReset) { ptValPipe := 0 } otherwise { ptValPipe := (ptValPipe(9 downto 0) ## ppValD2).asUInt }

  // =========================================================================
  // 3. 128-pt Radix-2^2 DIF SDF FFT (Zero-Bubble 14x Streaming)
  // =========================================================================
  val sdf = new Stage1SdfFft128
  sdf.io.softReset := io.softReset
  sdf.io.inValid   := ptValPipe(10)
  sdf.io.inData    := preMul.io.res

  // =========================================================================
  // 4. 8-Bank 2048 x 36-bit Natural-Order Ring + 7-Tap Combine
  // =========================================================================
  val banks = Seq.fill(8)(new SdpBram(Bits(36 bits), 2048))

  // Write side: scatter bit-reversed q & pass p into natural address 14*bitrev7(q) + p (registered before 32x DP16KD!)
  val sdfWrP       = RegInit(U(0, 4 bits))
  val sdfWrQ       = RegInit(U(0, 7 bits))
  val wrHopDonePre = False
  when(io.softReset) {
    sdfWrP := 0; sdfWrQ := 0
  } elsewhen (sdf.io.outValid) {
    when(sdfWrQ === U(127, 7 bits)) {
      sdfWrQ := 0
      when(sdfWrP === U(13, 4 bits)) {
        sdfWrP       := 0
        wrHopDonePre := True
      } otherwise {
        sdfWrP := sdfWrP + 1
      }
    } otherwise {
      sdfWrQ := sdfWrQ + 1
    }
  }
  val wrHopDoneR = RegNext(wrHopDonePre && !io.softReset, init = False)
  wrHopDone := wrHopDoneR

  val bitrevQ   = sdfWrQ.reversed
  val qTimes14  = ((bitrevQ.resize(11 bits) |<< 4) - (bitrevQ.resize(11 bits) |<< 1)).resize(11 bits)
  val natWrAddr = (qTimes14 + sdfWrP.resize(11 bits)).resize(11 bits)
  val sdfWrBits = sdf.io.outData.re.asBits ## sdf.io.outData.im.asBits

  val bankWrValR = RegNext(sdf.io.outValid && !io.softReset, init = False)
  val bankWrBoot = new ClockingArea(bootCd) {
    val wrBankR = RegNext(ppBoot.curWrBankIdx, init = U(0, 3 bits))
    val wrAddrR = RegNext(natWrAddr, init = U(0, 11 bits))
    val wrDataR = RegNext(sdfWrBits, init = B(0, 36 bits))
  }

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
    // So when hopStartPl is True, hopIdx == m + 1; hopGe8R || hopIdx(3) is 0-CCU exact match for hopIdx >= 8!
    when(hopStartPl && (hopGe8R || hopIdx(3))) {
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
    banks(bIdx).io.wrEn   := bankWrValR && (bankWrBoot.wrBankR === U(bIdx, 3 bits))
    banks(bIdx).io.wrAddr := bankWrBoot.wrAddrR
    banks(bIdx).io.wrData := bankWrBoot.wrDataR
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
    val baseD3 = RegNext(baseD2, init = U(0, 3 bits))
    val pD1    = RegNext(combBoot.rdP, init = U(0, 4 bits))
    val pD2    = RegNext(pD1, init = U(0, 4 bits))
    val pD3    = RegNext(pD2, init = U(0, 4 bits))
    val pD4    = RegNext(pD3, init = U(0, 4 bits))
    // Delay binK (0..1791) and winStart through 15 pipeline stages:
    // 2 (BRAM) + 2 (2-stage rotator) + 2 (pre-add+rnd) + 2 (DspMul18) + 3 (2-in sum tree) + 2 (Q5.16) + 2 (Q4.14) = 15 cycles
    val kPipe = Vec(RegInit(U(0, 11 bits)), 15)
    kPipe(0) := combBoot.rdAddr
    for (i <- 1 until 15) kPipe(i) := kPipe(i - 1)
    val wsPipe = Vec(RegInit(U(0, 48 bits)), 15)
    wsPipe(0) := combBoot.winStart
    for (i <- 1 until 15) wsPipe(i) := wsPipe(i - 1)
  }

  val combValPipe = RegInit(U(0, 15 bits))
  when(io.softReset) { combValPipe := 0 } otherwise { combValPipe := (combValPipe(13 downto 0) ## combActive).asUInt }

  // Stages 3..4: 2-stage 4:1 -> 2:1 pipelined cyclic barrel rotator (cuts 8.03 ns cross-BRAM 8:1 MUX!)
  val tapsLo = Vec(Reg(ComplexSInt(18)), 7)
  val tapsHi = Vec(Reg(ComplexSInt(18)), 7)
  val taps   = Vec(Reg(ComplexSInt(18)), 7)
  for (t <- 0 until 7) {
    val sel3  = (cPipeBoot.baseD2 + U(t, 3 bits)).resize(3 bits)
    val selLo = sel3(1 downto 0)
    tapsLo(t) := bankVec(U(0, 1 bit) @@ selLo)
    tapsHi(t) := bankVec(U(1, 1 bit) @@ selLo)
    val sel3D3 = (cPipeBoot.baseD3 + U(t, 3 bits)).resize(3 bits)
    taps(t) := Mux(sel3D3(2), tapsHi(t), tapsLo(t))
  }

  // Stage 5..6: 2-stage Conjugate / anti-conjugate pre-adders -> convergent >>> 1 (1 carry/cycle!)
  val (cMat, sMat) = RomGenerator.combineCoeffs
  val spNeg        = cPipeBoot.pD4(0) // odd p => s_p = -1

  val uRRaw  = Vec(Reg(SInt(19 bits)), 3)
  val uIRaw  = Vec(Reg(SInt(19 bits)), 3)
  val vRRaw  = Vec(Reg(SInt(19 bits)), 3)
  val vIRaw  = Vec(Reg(SInt(19 bits)), 3)
  val uRReg  = Vec(Reg(SInt(18 bits)), 3)
  val uIReg  = Vec(Reg(SInt(18 bits)), 3)
  val vRReg  = Vec(Reg(SInt(18 bits)), 3)
  val vIReg  = Vec(Reg(SInt(18 bits)), 3)
  val cTwD1     = Vec(Reg(SInt(18 bits)), 3)
  val sTwD1     = Vec(Reg(SInt(18 bits)), 3)
  val sTwNegD1  = Vec(Reg(SInt(18 bits)), 3)
  val cTwReg    = Vec(Reg(SInt(18 bits)), 3)
  val sTwReg    = Vec(Reg(SInt(18 bits)), 3)
  val sTwNegReg = Vec(Reg(SInt(18 bits)), 3)

  for (bIdx <- 0 until 3) {
    val b  = bIdx + 1 // 1, 2, 3
    val aR = taps(b).re.resize(19 bits)
    val aI = taps(b).im.resize(19 bits)
    val cR = taps(7 - b).re.resize(19 bits)
    val cI = taps(7 - b).im.resize(19 bits)

    // Avoid -cR/-cI pre-negation carry chain: choose +/- directly
    val sumRe = aR + cR
    val difRe = aR - cR
    val sumIm = aI + cI
    val difIm = aI - cI

    uRRaw(bIdx) := Mux(spNeg, difRe, sumRe)
    uIRaw(bIdx) := Mux(spNeg, sumIm, difIm)
    vRRaw(bIdx) := Mux(spNeg, difIm, sumIm)
    // vIRaw stores -(spCr - aR): for spNeg=0 => aR - cR = difRe; for spNeg=1 => aR + cR = sumRe.
    // Compensated bit-exactly by multiplying against -sMat in mulVI (0 negation carry!)
    vIRaw(bIdx) := Mux(spNeg, sumRe, difRe)

    val cVec    = Vec(cMat(bIdx).map(v => S(v, 18 bits)))
    val sVec    = Vec(sMat(bIdx).map(v => S(v, 18 bits)))
    val sNegVec = Vec(sMat(bIdx).map(v => S(-v, 18 bits)))
    cTwD1(bIdx)    := cVec(cPipeBoot.pD4)
    sTwD1(bIdx)    := sVec(cPipeBoot.pD4)
    sTwNegD1(bIdx) := sNegVec(cPipeBoot.pD4)

    uRReg(bIdx)     := FixedPointOps.roundConvergentShift(uRRaw(bIdx), 1).resize(18 bits)
    uIReg(bIdx)     := FixedPointOps.roundConvergentShift(uIRaw(bIdx), 1).resize(18 bits)
    vRReg(bIdx)     := FixedPointOps.roundConvergentShift(vRRaw(bIdx), 1).resize(18 bits)
    vIReg(bIdx)     := FixedPointOps.roundConvergentShift(vIRaw(bIdx), 1).resize(18 bits)
    cTwReg(bIdx)    := cTwD1(bIdx)
    sTwReg(bIdx)    := sTwD1(bIdx)
    sTwNegReg(bIdx) := sTwNegD1(bIdx)
  }

  // Delay tap(0) by 2 (pre-add+rnd) + 2 (DspMul18) = 4 cycles to align with multiplier products
  val z0D4 = RegNext(RegNext(RegNext(RegNext(taps(0)))))

  // Stages 6..7: 12x single-cycle <=18x18 DSP multipliers
  val mulUR = Seq.fill(3)(new DspMul18(18, 18))
  val mulUI = Seq.fill(3)(new DspMul18(18, 18))
  val mulVR = Seq.fill(3)(new DspMul18(18, 18))
  val mulVI = Seq.fill(3)(new DspMul18(18, 18))
  for (bIdx <- 0 until 3) {
    mulUR(bIdx).io.a := uRReg(bIdx); mulUR(bIdx).io.b := cTwReg(bIdx)
    mulUI(bIdx).io.a := uIReg(bIdx); mulUI(bIdx).io.b := sTwReg(bIdx)
    mulVR(bIdx).io.a := vRReg(bIdx); mulVR(bIdx).io.b := cTwReg(bIdx)
    mulVI(bIdx).io.a := vIReg(bIdx); mulVI(bIdx).io.b := sTwNegReg(bIdx)
  }

  // Stage 8..10: Pure 2-input 3-stage 39-bit binary adder tree (1 carry chain per cycle for 4-LUT FPGAs)
  val z0ReD5   = RegNext(z0D4.re)
  val z0ImD5   = RegNext(z0D4.im)
  val accReA   = RegNext(mulUR(0).io.p.resize(39 bits) + mulUI(0).io.p.resize(39 bits))
  val accReB   = RegNext(mulUR(1).io.p.resize(39 bits) + mulUI(1).io.p.resize(39 bits))
  val accReC   = RegNext(mulUR(2).io.p.resize(39 bits) + mulUI(2).io.p.resize(39 bits))
  val accImA   = RegNext(mulVR(0).io.p.resize(39 bits) + mulVI(0).io.p.resize(39 bits))
  val accImB   = RegNext(mulVR(1).io.p.resize(39 bits) + mulVI(1).io.p.resize(39 bits))
  val accImC   = RegNext(mulVR(2).io.p.resize(39 bits) + mulVI(2).io.p.resize(39 bits))

  val accReAB  = RegNext(accReA + accReB)
  val accReCZ  = RegNext(accReC + (z0ReD5.resize(39 bits) |<< 16))
  val accImAB  = RegNext(accImA + accImB)
  val accImCZ  = RegNext(accImC + (z0ImD5.resize(39 bits) |<< 16))

  val accReReg = RegNext(accReAB + accReCZ)
  val accImReg = RegNext(accImAB + accImCZ)

  // Stage 11..14: Split 39b rnd -> 21b sat -> Q4.14 rnd -> 18b sat (cuts 8.45 ns magRe18/magIm18!)
  val rndRe24  = RegNext(FixedPointOps.roundConvergentShift(accReReg, 16))
  val rndIm24  = RegNext(FixedPointOps.roundConvergentShift(accImReg, 16))
  val combRe21 = RegNext(FixedPointOps.satSigned(rndRe24, 21))
  val combIm21 = RegNext(FixedPointOps.satSigned(rndIm24, 21))
  val magRndRe = RegNext(FixedPointOps.roundConvergentShift(combRe21, cfg.combineMagShift))
  val magRndIm = RegNext(FixedPointOps.roundConvergentShift(combIm21, cfg.combineMagShift))
  val magRe18  = RegNext(FixedPointOps.satSigned(magRndRe, 18))
  val magIm18  = RegNext(FixedPointOps.satSigned(magRndIm, 18))

  io.outValid    := combValPipe(14)
  io.outBinK     := cPipeBoot.kPipe(14)
  io.outWinStart := cPipeBoot.wsPipe(14)
  io.outMagRe    := magRe18
  io.outMagIm    := magIm18
}
