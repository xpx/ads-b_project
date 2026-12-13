package adsb.core

import adsb.dsp.{ComplexSInt, FixedPointOps}
import spinal.core._
import spinal.lib._

/** Stage 0: Bit-accurate Gated Digital DC Blocker matching sim/golden_model/stage0_dc_blocker.py.
  *
  * 3-cycle micro-pipelined FSM (42.67 Msps max throughput = 5.3x headroom over 8 Msps real-time;
  * s_axis_iq_tready == 100% at 8 Msps / CLK_DIV=16) for 128+ MHz closure on Lattice ECP5 -6:
  *   - State 0 (IDLE): accept sample on inIq.fire; compute biased dcAcc + halfR, -dcAcc, quiet gate.
  *   - State 1 (SHIFT): barrel-shift roundAccToQ15 -> dcI/dcQ and ((-dcAcc) >> alphaShift) + dcAcc + (x<<4).
  *   - State 2 (COMMIT): symmetrically saturate dcAccI/Q & outData = satSigned(x - dc), assert outValid.
  * Zero async resets; datapath regs live in BOOT domain.
  */
class Stage0DcBlocker extends Component {
  val io = new Bundle {
    val inIq  = slave Stream (ComplexSInt(16))
    val outIq = master Stream (ComplexSInt(16))
    val csr   = in(AdsbCsrConfig())
  }

  val state    = RegInit(U(0, 3 bits)) // 0=IDLE, 1=COARSE_SH, 2=FINE_SH, 3=TIE_ACC, 4=COMMIT
  val outValid = RegInit(False)
  val dcAccI   = RegInit(S(0, 32 bits))
  val dcAccQ   = RegInit(S(0, 32 bits))

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // Pre-registered CSR-derived shift constants via 13-entry constant LUTs (0 carries, 1 LUT!)
  val alphaClamp = Mux(io.csr.dcAlphaShift > U(12, 4 bits), U(12, 4 bits), io.csr.dcAlphaShift)
  val halfLut    = Vec((0 to 12).map(a => S(BigInt(1) << (a + 3), 33 bits)))
  val maskLut    = Vec((0 to 12).map(a => U((BigInt(1) << (a + 4)) - 1, 32 bits)))
  val accMaxLut  = Vec((0 to 12).map(a => S((BigInt(1) << (a + 19)) - 1, 33 bits)))
  val accMinLut  = Vec((0 to 12).map(a => S(-((BigInt(1) << (a + 19)) - 1), 33 bits)))
  val csrBoot = new ClockingArea(bootCd) {
    val alphaShiftR = RegNext(alphaClamp, init = U(12, 4 bits))
    val accShiftR   = RegNext((alphaShiftR.resize(5 bits) + U(4, 5 bits)), init = U(16, 5 bits))
    val halfR       = RegNext(halfLut(alphaShiftR), init = S(1L << 15, 33 bits))
    val maskR       = RegNext(maskLut(alphaShiftR), init = U((1L << 16) - 1, 32 bits))
    val accMaxR     = RegNext(accMaxLut(alphaShiftR), init = S((1L << 31) - 1, 33 bits))
    val accMinR     = RegNext(accMinLut(alphaShiftR), init = S(-((1L << 31) - 1), 33 bits))
  }

  val bootArea = new ClockingArea(bootCd) {
    val xiR       = RegInit(S(0, 16 bits))
    val xqR       = RegInit(S(0, 16 bits))
    val absIR     = RegInit(U(0, 16 bits))
    val absQR     = RegInit(U(0, 16 bits))
    val enR       = RegInit(True)
    val gateOkR   = RegInit(False)
    val biasedI  = RegInit(S(0, 33 bits))
    val biasedQ  = RegInit(S(0, 33 bits))
    val negAccI  = RegInit(S(0, 33 bits))
    val negAccQ  = RegInit(S(0, 33 bits))
    val decCoarseI = RegInit(S(0, 33 bits))
    val decCoarseQ = RegInit(S(0, 33 bits))
    val decIR      = RegInit(S(0, 33 bits))
    val decQR      = RegInit(S(0, 33 bits))
    val accPlusXI  = RegInit(S(0, 33 bits))
    val accPlusXQ  = RegInit(S(0, 33 bits))
    val yCoarseI   = RegInit(S(0, 29 bits))
    val yCoarseQ   = RegInit(S(0, 29 bits))
    val yIR        = RegInit(S(0, 18 bits))
    val yQR        = RegInit(S(0, 18 bits))
    val maskLowI  = RegInit(U(0, 32 bits))
    val maskLowQ  = RegInit(U(0, 32 bits))
    val dcIR      = RegInit(S(0, 18 bits))
    val dcQR      = RegInit(S(0, 18 bits))
    val diffIR    = RegInit(S(0, 18 bits))
    val diffQR    = RegInit(S(0, 18 bits))
    val nextAccI  = RegInit(S(0, 33 bits))
    val nextAccQ  = RegInit(S(0, 33 bits))
    val satHiI    = RegInit(False)
    val satLoI    = RegInit(False)
    val satHiQ    = RegInit(False)
    val satLoQ    = RegInit(False)
    val outData   = Reg(ComplexSInt(16))
    outData.re init S(0, 16 bits)
    outData.im init S(0, 16 bits)
  }

  val canEmit = !outValid || io.outIq.ready
  io.inIq.ready    := (state === U(0, 3 bits)) && canEmit
  io.outIq.valid   := outValid
  io.outIq.payload := bootArea.outData

  // Input sample wires
  val xi = io.inIq.payload.re
  val xq = io.inIq.payload.im

  // Pre-registered symmetric saturation bounds
  val accMax = csrBoot.accMaxR
  val accMin = csrBoot.accMinR

  when(io.csr.softReset) {
    state    := 0
    outValid := False
    dcAccI   := S(0, 32 bits)
    dcAccQ   := S(0, 32 bits)
  } otherwise {
    when(outValid && io.outIq.ready) {
      outValid := False
    }

    switch(state) {
      is(U(0, 3 bits)) {
        when(io.inIq.valid && canEmit) {
          bootArea.xiR     := xi
          bootArea.xqR     := xq
          bootArea.enR     := io.csr.enableDcBlocker
          bootArea.biasedI := dcAccI.resize(33 bits) + csrBoot.halfR
          bootArea.biasedQ := dcAccQ.resize(33 bits) + csrBoot.halfR
          bootArea.negAccI := -dcAccI.resize(33 bits)
          bootArea.negAccQ := -dcAccQ.resize(33 bits)
          state            := U(1, 3 bits)
        }
      }
      is(U(1, 3 bits)) {
        // Coarse 4-bit-step barrel shift (1 LUT level!), |I|/|Q|, tie mask, and dcAcc + (x<<4)
        def coarseAccShift(v: SInt, hi: UInt): SInt = {
          val r = SInt(29 bits)
          switch(hi) {
            is(U(1, 3 bits)) { r := v(32 downto 4) }
            is(U(2, 3 bits)) { r := v(32 downto 8).resize(29 bits) }
            is(U(3, 3 bits)) { r := v(32 downto 12).resize(29 bits) }
            default { r := v(32 downto 16).resize(29 bits) }
          }
          r
        }
        def coarseAlphaShift(v: SInt, hi: UInt): SInt = {
          val r = SInt(33 bits)
          switch(hi) {
            is(U(0, 2 bits)) { r := v }
            is(U(1, 2 bits)) { r := v(32 downto 4).resize(33 bits) }
            is(U(2, 2 bits)) { r := v(32 downto 8).resize(33 bits) }
            default { r := v(32 downto 12).resize(33 bits) }
          }
          r
        }
        val accHi   = csrBoot.accShiftR(4 downto 2)
        val alphaHi = csrBoot.alphaShiftR(3 downto 2)
        bootArea.absIR      := bootArea.xiR.abs
        bootArea.absQR      := bootArea.xqR.abs
        bootArea.yCoarseI   := coarseAccShift(bootArea.biasedI, accHi)
        bootArea.yCoarseQ   := coarseAccShift(bootArea.biasedQ, accHi)
        bootArea.maskLowI   := bootArea.biasedI.asUInt(31 downto 0) & csrBoot.maskR
        bootArea.maskLowQ   := bootArea.biasedQ.asUInt(31 downto 0) & csrBoot.maskR
        bootArea.decCoarseI := coarseAlphaShift(bootArea.negAccI, alphaHi)
        bootArea.decCoarseQ := coarseAlphaShift(bootArea.negAccQ, alphaHi)
        bootArea.accPlusXI  := dcAccI.resize(33 bits) + (bootArea.xiR.resize(33 bits) |<< 4)
        bootArea.accPlusXQ  := dcAccQ.resize(33 bits) + (bootArea.xqR.resize(33 bits) |<< 4)
        state               := U(2, 3 bits)
      }
      is(U(2, 3 bits)) {
        // Fine 0..3-bit shift (1 LUT level!)
        def fineShift29(v: SInt, lo: UInt): SInt = {
          val r = SInt(18 bits)
          switch(lo) {
            is(U(0, 2 bits)) { r := v(17 downto 0) }
            is(U(1, 2 bits)) { r := v(18 downto 1) }
            is(U(2, 2 bits)) { r := v(19 downto 2) }
            default { r := v(20 downto 3) }
          }
          r
        }
        def fineShift33(v: SInt, lo: UInt): SInt = {
          val r = SInt(33 bits)
          switch(lo) {
            is(U(0, 2 bits)) { r := v }
            is(U(1, 2 bits)) { r := v(32 downto 1).resize(33 bits) }
            is(U(2, 2 bits)) { r := v(32 downto 2).resize(33 bits) }
            default { r := v(32 downto 3).resize(33 bits) }
          }
          r
        }
        val accLo   = csrBoot.accShiftR(1 downto 0)
        val alphaLo = csrBoot.alphaShiftR(1 downto 0)
        bootArea.yIR   := fineShift29(bootArea.yCoarseI, accLo)
        bootArea.yQR   := fineShift29(bootArea.yCoarseQ, accLo)
        bootArea.decIR := fineShift33(bootArea.decCoarseI, alphaLo)
        bootArea.decQR := fineShift33(bootArea.decCoarseQ, alphaLo)
        state          := U(3, 3 bits)
      }
      is(U(3, 3 bits)) {
        // Convergent tie-to-even clear, quiet-sample gate compare, & single-add nextAcc update
        val mag    = bootArea.absIR.resize(17 bits) + bootArea.absQR.resize(17 bits)
        val isTieI = bootArea.maskLowI === U(0, 32 bits)
        val isTieQ = bootArea.maskLowQ === U(0, 32 bits)
        bootArea.gateOkR  := bootArea.enR && (mag < io.csr.dcGateThresh.resize(17 bits))
        bootArea.dcIR     := Mux(isTieI, (bootArea.yIR(17 downto 1) ## False).asSInt, bootArea.yIR)
        bootArea.dcQR     := Mux(isTieQ, (bootArea.yQR(17 downto 1) ## False).asSInt, bootArea.yQR)
        bootArea.nextAccI := bootArea.accPlusXI + bootArea.decIR
        bootArea.nextAccQ := bootArea.accPlusXQ + bootArea.decQR
        state             := U(4, 3 bits)
      }
      is(U(4, 3 bits)) {
        // Precompute saturation flags & raw diff (separates 18b sub from satSigned + outData mux!)
        bootArea.diffIR := bootArea.xiR.resize(18 bits) - bootArea.dcIR
        bootArea.diffQR := bootArea.xqR.resize(18 bits) - bootArea.dcQR
        bootArea.satHiI := bootArea.nextAccI > accMax
        bootArea.satLoI := bootArea.nextAccI < accMin
        bootArea.satHiQ := bootArea.nextAccQ > accMax
        bootArea.satLoQ := bootArea.nextAccQ < accMin
        state           := U(5, 3 bits)
      }
      default {
        val subI = FixedPointOps.satSigned(bootArea.diffIR, 16)
        val subQ = FixedPointOps.satSigned(bootArea.diffQR, 16)
        val bypI = FixedPointOps.satSigned(bootArea.xiR, 16)
        val bypQ = FixedPointOps.satSigned(bootArea.xqR, 16)
        bootArea.outData.re := Mux(bootArea.enR, subI, bypI)
        bootArea.outData.im := Mux(bootArea.enR, subQ, bypQ)
        outValid := True
        when(bootArea.gateOkR) {
          dcAccI := Mux(bootArea.satHiI, accMax(31 downto 0), Mux(bootArea.satLoI, accMin(31 downto 0), bootArea.nextAccI(31 downto 0)))
          dcAccQ := Mux(bootArea.satHiQ, accMax(31 downto 0), Mux(bootArea.satLoQ, accMin(31 downto 0), bootArea.nextAccQ(31 downto 0)))
        }
        state := U(0, 3 bits)
      }
    }
  }
}
