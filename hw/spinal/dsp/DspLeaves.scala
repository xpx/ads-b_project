package adsb.dsp

import spinal.core._

/** Signed complex sample bundle. */
case class ComplexSInt(width: Int) extends Bundle {
  val re = SInt(width bits)
  val im = SInt(width bits)

  def assignZero(): Unit = {
    re := S(0, width bits)
    im := S(0, width bits)
  }
}

/** Audited signed <=18x18 multiplier leaf for single-DSP inference across all 4 FPGA vendors
  * (Xilinx DSP48E1, Lattice ECP5 MULT18X18D, Intel Cyclone IV/V, Microchip PolarFire MACC_PA).
  *
  * Strictly reset-free pipeline registers (2-cycle latency: A/B reg -> M reg) so every
  * synthesis tool absorbs all pipeline registers inside the hard DSP slice.
  */
class DspMul18(val aWidth: Int, val bWidth: Int) extends Component {
  require(aWidth >= 2 && aWidth <= 18, s"DspMul18 operand 'a' width $aWidth violates <=18-bit cross-vendor rule")
  require(bWidth >= 2 && bWidth <= 18, s"DspMul18 operand 'b' width $bWidth violates <=18-bit cross-vendor rule")

  val io = new Bundle {
    val a = in SInt (aWidth bits)
    val b = in SInt (bWidth bits)
    val p = out SInt (aWidth + bWidth bits)
  }

  // Strictly reset-free for hard DSP A/B/M register packing
  val aReg = RegNext(io.a)
  val bReg = RegNext(io.b)
  val mReg = RegNext(aReg * bReg)
  io.p := mReg
}

/** Standard 4-multiplier complex multiplier (<=18x18 signed) with convergent rounding and
  * symmetric saturation. Exact match to `complex_mul18` in sim/golden_model/fixed_point.py.
  *
  * Fixed latency = 5 clock cycles (all datapath registers strictly reset-free):
  *   Cycle 1: A/B input regs (inside 4x DspMul18)
  *   Cycle 2: M product regs (inside 4x DspMul18)
  *   Cycle 3: Pure 2-input post-adder regs (RR-II, RI+IR)
  *   Cycle 4: Half-LSB rounding bias regs (+half; upper-slice carry only)
  *   Cycle 5: Tie-to-even clear + zero-carry symmetric saturation output regs
  */
class ComplexMul18(
    val aWidth: Int,
    val bWidth: Int,
    val shift: Int,
    val outBits: Int = 18,
) extends Component {
  require(aWidth >= 2 && aWidth <= 18, s"ComplexMul18 aWidth=$aWidth violates <=18 rule")
  require(bWidth >= 2 && bWidth <= 18, s"ComplexMul18 bWidth=$bWidth violates <=18 rule")
  require(shift >= 1, s"ComplexMul18 requires shift >= 1, got $shift")

  val io = new Bundle {
    val a   = in(ComplexSInt(aWidth))
    val b   = in(ComplexSInt(bWidth))
    val res = out(ComplexSInt(outBits))
  }

  val mulRR = new DspMul18(aWidth, bWidth)
  val mulII = new DspMul18(aWidth, bWidth)
  val mulRI = new DspMul18(aWidth, bWidth)
  val mulIR = new DspMul18(aWidth, bWidth)

  mulRR.io.a := io.a.re; mulRR.io.b := io.b.re
  mulII.io.a := io.a.im; mulII.io.b := io.b.im
  mulRI.io.a := io.a.re; mulRI.io.b := io.b.im
  mulIR.io.a := io.a.im; mulIR.io.b := io.b.re

  // Stage 3: Pure 2-input DSP post-adder (2 extra sign bits prevent any overflow)
  val pWidth   = aWidth + bWidth + 2
  val half     = S(BigInt(1) << (shift - 1), pWidth bits)
  val reRawReg = RegNext(mulRR.io.p.resize(pWidth) - mulII.io.p.resize(pWidth))
  val imRawReg = RegNext(mulRI.io.p.resize(pWidth) + mulIR.io.p.resize(pWidth))

  // Stage 4: Constant half-LSB bias injection (separates +half from 38b sub/add AND from satSigned!)
  val rePReg = RegNext(reRawReg + half)
  val imPReg = RegNext(imRawReg + half)

  // Stage 5: Zero-carry tie-to-even clear + zero-carry symmetric saturation
  def finishRoundSat(pReg: SInt): SInt = {
    val shifted = pReg(pWidth - 1 downto shift)
    val isTie   = pReg(shift - 1 downto 0) === 0
    val even    = Mux(isTie, (shifted(shifted.getWidth - 1 downto 1) ## False).asSInt, shifted)
    FixedPointOps.satSigned(even, outBits)
  }

  io.res.re := RegNext(finishRoundSat(rePReg))
  io.res.im := RegNext(finishRoundSat(imPReg))
}

/** 0-DSP shift-add multiply by sqrt(2)/2 = 92682 / 2^17 (exact match to csd_mul_inv_sqrt2).
  * 92682 = 2^16 + 2^14 + 2^13 + 2^11 + 2^9 + 2^3 + 2^1 (4-cycle 2-input adder tree for 128+ MHz).
  */
class CsdMulInvSqrt2(val width: Int = 18) extends Component {
  val io = new Bundle {
    val x   = in SInt (width bits)
    val res = out SInt (width bits)
  }

  val xExt   = io.x.resize(width + 18 bits)
  val s1a0   = RegNext((xExt |<< 16) + (xExt |<< 14))
  val s1a1   = RegNext((xExt |<< 13) + (xExt |<< 11))
  val s1b0   = RegNext((xExt |<< 9) + (xExt |<< 3))
  // Fold half-LSB rounding bias (2^16) into s1b1 to eliminate an adder on the output cycle
  val s1b1   = RegNext((xExt |<< 1) + S(BigInt(1) << 16, width + 18 bits))
  val s2a    = RegNext(s1a0 + s1a1)
  val s2b    = RegNext(s1b0 + s1b1)
  val biased = RegNext(s2a + s2b)
  val yShift = biased(width + 17 downto 17)
  val isTie  = biased(16 downto 0) === 0
  val yEven  = (yShift(yShift.getWidth - 1 downto 1) ## False).asSInt
  io.res := RegNext(FixedPointOps.satSigned(Mux(isTie, yEven, yShift), width))
}
