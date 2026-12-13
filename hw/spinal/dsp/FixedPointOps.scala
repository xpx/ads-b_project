package adsb.dsp

import spinal.core._

/** Bit-accurate fixed-point primitives matching sim/golden_model/fixed_point.py.
  *
  * Enforces the zero-async-reset, initial-value-first FPGA reset policy:
  * - `bootClockDomain` creates a derived reset-free BOOT domain emitting FPGA initial values.
  * - All arithmetic helpers are combinational so callers place reset-free or BOOT pipeline regs explicitly.
  */
object FixedPointOps {

  /** Derive a BOOT-only (power-on initial value, zero reset fanout) clock domain from `cd`. */
  def bootClockDomain(cd: ClockDomain): ClockDomain =
    ClockDomain(
      clock = cd.clock,
      frequency = cd.frequency,
      config = ClockDomainConfig(
        clockEdge = RISING,
        resetKind = BOOT,
      ),
    )

  /** Symmetric signed saturation to [-(2^(bits-1)-1), +(2^(bits-1)-1)]. */
  def satSigned(x: SInt, bits: Int): SInt = {
    require(bits >= 2, s"satSigned requires bits >= 2, got $bits")
    val maxVal = (BigInt(1) << (bits - 1)) - 1
    val minVal = -maxVal
    val res    = SInt(bits bits)
    if (x.getWidth < bits) {
      res := x.resized
    } else if (x.getWidth == bits) {
      // Only -2^(bits-1) violates symmetric saturation
      val mostNeg = -(BigInt(1) << (bits - 1))
      when(x === S(mostNeg, bits bits)) {
        res := S(minVal, bits bits)
      } otherwise {
        res := x
      }
    } else {
      val hi = S(maxVal, x.getWidth bits)
      val lo = S(minVal, x.getWidth bits)
      when(x > hi) {
        res := S(maxVal, bits bits)
      } elsewhen (x < lo) {
        res := S(minVal, bits bits)
      } otherwise {
        res := x(bits - 1 downto 0)
      }
    }
    res
  }

  /** Unsigned saturation to [0, 2^bits - 1]. */
  def satUnsigned(x: UInt, bits: Int): UInt = {
    require(bits >= 1, s"satUnsigned requires bits >= 1, got $bits")
    if (x.getWidth <= bits) {
      x.resized
    } else {
      val maxVal = (BigInt(1) << bits) - 1
      val ovf    = x(x.getWidth - 1 downto bits).orR
      Mux(ovf, U(maxVal, bits bits), x(bits - 1 downto 0))
    }
  }

  /** Exact two's-complement round-to-nearest-even (ROUNDTOEVEN) arithmetic right shift. */
  def roundConvergentShift(x: SInt, shift: Int): SInt = {
    if (shift <= 0) {
      x
    } else {
      require(x.getWidth > shift, s"Input width ${x.getWidth} must exceed shift $shift")
      val half   = BigInt(1) << (shift - 1)
      val xExt   = x.resize(x.getWidth + 1)
      val biased = xExt + S(half, xExt.getWidth bits)
      val y      = (biased >> shift).resize(xExt.getWidth - shift)
      // (x & ((1 << shift) - 1)) == half  <=>  (biased & ((1 << shift) - 1)) == 0
      val isTie  = biased(shift - 1 downto 0) === 0
      val yEven  = (y(y.getWidth - 1 downto 1) ## False).asSInt
      Mux(isTie, yEven, y)
    }
  }

  /** Combinational Count Leading Zeros (0 when MSB=1, W when x==0). */
  def clzUInt(x: UInt): UInt = {
    val w      = x.getWidth
    val resW   = log2Up(w + 1)
    val result = U(w, resW bits)
    val out    = UInt(resW bits)
    out := result
    for (i <- 0 until w) {
      when(x(i)) {
        out := U(w - 1 - i, resW bits)
      }
    }
    out
  }

  /** Pack 36-bit unsigned power into 18-bit E6M12 floating format (exact match to fixed_point.py). */
  def packE6m12(u36: UInt): UInt = {
    require(u36.getWidth == 36, s"packE6m12 expects 36-bit UInt, got ${u36.getWidth}")
    val lz    = clzUInt(u36) // 0..36 (6 bits)
    val msb   = (U(35, 6 bits) - lz).resize(6) // valid when u36 >= 4096 -> msb in 12..35
    val exp   = (msb - U(11, 6 bits)).resize(6) // 1..24
    val shift = exp(4 downto 0) // 0..24
    val mant  = (u36 >> shift)(11 downto 0)
    val sub   = u36(35 downto 12) === 0
    Mux(sub, u36(17 downto 0), exp @@ mant)
  }

  /** Unpack 18-bit E6M12 code back to 36-bit unsigned integer. */
  def unpackE6m12(code: UInt): UInt = {
    require(code.getWidth == 18, s"unpackE6m12 expects 18-bit UInt, got ${code.getWidth}")
    val exp  = code(16 downto 12) // 0..24 fits in 5 bits
    val mant = code(11 downto 0)
    (mant.resize(36 bits) |<< exp).resize(36 bits)
  }

  // 16-segment piecewise-linear LUT for log2(1 + i/16) in Q0.12 (0..4096)
  val pwlLog2Lut: Seq[Int] = (0 to 16).map(i => Math.round(Math.log(1.0 + i / 16.0) / Math.log(2.0) * 4096.0).toInt)

  /** 16-segment piecewise-linear log2(u) in signed Q8.8 (exact match to pwl_log2_q8_8). */
  def pwlLog2Q8_8(u: UInt): SInt = {
    val w = u.getWidth
    require(w >= 13 && w <= 64, s"pwlLog2Q8_8 expects width in [13, 64], got $w")
    val lz      = clzUInt(u)
    val k       = (U(w - 1, lz.getWidth bits) - lz).resize(8 bits)
    val norm    = (u |<< lz).resize(w bits)
    val frac12  = norm(w - 2 downto w - 13)
    val seg     = frac12(11 downto 8) // 0..15
    val sub     = frac12(7 downto 0)  // 0..255
    val lutY0   = Vec(pwlLog2Lut.take(16).map(v => U(v, 13 bits)))
    val lutDiff = Vec((0 until 16).map(i => U(pwlLog2Lut(i + 1) - pwlLog2Lut(i), 9 bits)))
    val y0      = lutY0(seg)
    val diff    = lutDiff(seg)
    // diff (9b) * sub (8b) = 17b LUT multiply (0 DSPs)
    val interp   = ((diff * sub) + U(128, 17 bits)) >> 8 // 9 bits
    val fracQ012 = (y0 + interp.resize(13 bits)).resize(14 bits)
    val fracQ08  = roundConvergentShift(fracQ012.intoSInt, 4) // 11b signed
    val log2Val  = ((k.intoSInt.resize(16 bits) |<< 8) + fracQ08.resize(16 bits)).resize(16 bits)
    Mux(u === 0, S(-32767, 16 bits), log2Val)
  }

  /** 0-DSP conversion from log2 Q8.8 to 10*log10(x) dB in signed Q8.8.
    * Uses exact binary decomposition of 49321 = 2^15 + 2^14 + 2^7 + 2^5 + 2^3 + 2^0.
    */
  def log2ToDbQ8_8(log2Q8_8: SInt): SInt = {
    require(log2Q8_8.getWidth == 16, s"log2ToDbQ8_8 expects 16-bit SInt, got ${log2Q8_8.getWidth}")
    val x    = log2Q8_8.resize(33 bits)
    val prod = (x |<< 15) + (x |<< 14) + (x |<< 7) + (x |<< 5) + (x |<< 3) + x
    satSigned(roundConvergentShift(prod, 14), 16)
  }
}

/** 0-DSP iterative fractional restoring divider: computes floor((num << fracBits) / den)
  * assuming num < den (or clamps to maxOut when num >= den).
  * Zero async reset: working registers live in BOOT domain; only `busy`/`done` use sync reset.
  */
class FractionalRestoringDiv(val width: Int, val fracBits: Int) extends Component {
  val io = new Bundle {
    val start = in Bool ()
    val num   = in UInt (width bits)
    val den   = in UInt (width bits)
    val busy  = out Bool ()
    val done  = out Bool ()
    val quot  = out UInt (fracBits bits)
  }

  val busyReg = RegInit(False)
  val doneReg = RegInit(False)
  doneReg := False

  val bootCd = FixedPointOps.bootClockDomain(clockDomain)
  val bootArea = new ClockingArea(bootCd) {
    val cntReg  = RegInit(U(0, log2Up(fracBits + 1) bits))
    val remReg  = RegInit(U(0, width + 1 bits))
    val denReg  = RegInit(U(0, width + 1 bits))
    val quotReg = RegInit(U(0, fracBits bits))
  }

  when(io.start && !busyReg) {
    when(io.den === 0) {
      bootArea.quotReg := U(0, fracBits bits)
      doneReg          := True
    } elsewhen (io.num >= io.den) {
      bootArea.quotReg := U((BigInt(1) << fracBits) - 1, fracBits bits)
      doneReg          := True
    } otherwise {
      busyReg          := True
      bootArea.cntReg  := U(0, log2Up(fracBits + 1) bits)
      bootArea.remReg  := io.num.resized
      bootArea.denReg  := io.den.resized
      bootArea.quotReg := U(0, fracBits bits)
    }
  } elsewhen (busyReg) {
    val trial = (bootArea.remReg(width - 1 downto 0) ## False).asUInt // rem << 1
    val ge    = trial >= bootArea.denReg
    bootArea.remReg  := Mux(ge, trial - bootArea.denReg, trial)
    bootArea.quotReg := (bootArea.quotReg(fracBits - 2 downto 0) ## ge).asUInt
    when(bootArea.cntReg === U(fracBits - 1, log2Up(fracBits + 1) bits)) {
      busyReg := False
      doneReg := True
    } otherwise {
      bootArea.cntReg := bootArea.cntReg + 1
    }
  }

  io.busy := busyReg
  io.done := doneReg
  io.quot := bootArea.quotReg
}

/** 0-DSP iterative integer restoring divider: computes exact (quot, rem) = num / den.
  * Zero async reset: working registers live in BOOT domain; only `busy`/`done` use sync reset.
  */
class IntegerRestoringDiv(val numWidth: Int, val denWidth: Int) extends Component {
  val io = new Bundle {
    val start = in Bool ()
    val num   = in UInt (numWidth bits)
    val den   = in UInt (denWidth bits)
    val busy  = out Bool ()
    val done  = out Bool ()
    val quot  = out UInt (numWidth bits)
    val rem   = out UInt (denWidth bits)
  }

  val busyReg = RegInit(False)
  val doneReg = RegInit(False)
  doneReg := False

  val bootCd = FixedPointOps.bootClockDomain(clockDomain)
  val bootArea = new ClockingArea(bootCd) {
    val cntReg   = RegInit(U(0, log2Up(numWidth + 1) bits))
    val remReg   = RegInit(U(0, denWidth + 1 bits))
    val shiftReg = RegInit(U(0, numWidth bits))
    val denReg   = RegInit(U(0, denWidth + 1 bits))
    val quotReg  = RegInit(U(0, numWidth bits))
  }

  when(io.start && !busyReg) {
    when(io.den === 0) {
      bootArea.quotReg := U(0, numWidth bits)
      bootArea.remReg  := U(0, denWidth + 1 bits)
      doneReg          := True
    } otherwise {
      busyReg           := True
      bootArea.cntReg   := U(0, log2Up(numWidth + 1) bits)
      bootArea.remReg   := U(0, denWidth + 1 bits)
      bootArea.shiftReg := io.num
      bootArea.denReg   := io.den.resized
      bootArea.quotReg  := U(0, numWidth bits)
    }
  } elsewhen (busyReg) {
    val trial = (bootArea.remReg(denWidth - 1 downto 0) ## bootArea.shiftReg.msb).asUInt
    val ge    = trial >= bootArea.denReg
    bootArea.remReg   := Mux(ge, trial - bootArea.denReg, trial)
    bootArea.quotReg  := (bootArea.quotReg(numWidth - 2 downto 0) ## ge).asUInt
    bootArea.shiftReg := (bootArea.shiftReg(numWidth - 2 downto 0) ## False).asUInt
    when(bootArea.cntReg === U(numWidth - 1, log2Up(numWidth + 1) bits)) {
      busyReg := False
      doneReg := True
    } otherwise {
      bootArea.cntReg := bootArea.cntReg + 1
    }
  }

  io.busy := busyReg
  io.done := doneReg
  io.quot := bootArea.quotReg
  io.rem  := bootArea.remReg(denWidth - 1 downto 0)
}
