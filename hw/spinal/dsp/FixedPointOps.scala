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

  /** Symmetric signed saturation to [-(2^(bits-1)-1), +(2^(bits-1)-1)] (0-carry LUT tree). */
  def satSigned(x: SInt, bits: Int): SInt = {
    require(bits >= 2, s"satSigned requires bits >= 2, got $bits")
    val maxVal = (BigInt(1) << (bits - 1)) - 1
    val minVal = -maxVal
    val w      = x.getWidth
    if (w < bits) {
      x.resized
    } else if (w == bits) {
      // Only -2^(bits-1) violates symmetric saturation -> flip LSB to 1 (0 carry chains)
      val isMin = x.msb && !x(bits - 2 downto 0).orR
      (x(bits - 1 downto 1) ## (x(0) || isMin)).asSInt
    } else {
      // Zero-carry bit-sign overflow detection:
      // posOvf: x >= +2^(bits-1) <=> !x.msb && upperBits.orR
      // negOvf: x <= -2^(bits-1) <=> x.msb && (!upperBits.andR || !lowBits.orR)
      val upper  = x(w - 2 downto bits - 1)
      val posOvf = !x.msb && upper.orR
      val negOvf = x.msb && (!upper.andR || !x(bits - 2 downto 0).orR)
      val res    = SInt(bits bits)
      when(posOvf) {
        res := S(maxVal, bits bits)
      } elsewhen (negOvf) {
        res := S(minVal, bits bits)
      } otherwise {
        res := x(bits - 1 downto 0)
      }
      res
    }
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
      val y      = biased(xExt.getWidth - 1 downto shift)
      // (x & ((1 << shift) - 1)) == half  <=>  (biased & ((1 << shift) - 1)) == 0
      val isTie  = biased(shift - 1 downto 0) === 0
      val yEven  = (y(y.getWidth - 1 downto 1) ## False).asSInt
      Mux(isTie, yEven, y)
    }
  }

  /** Combinational O(log2 W) binary-tree Count Leading Zeros (0 when MSB=1, W when x==0). */
  def clzUInt(x: UInt): UInt = {
    val w    = x.getWidth
    val resW = log2Up(w + 1)
    val p2   = 1 << log2Up(w)

    def clzPow2(v: Bits): (Bool, Bits) = {
      val n = v.getWidth
      if (n == 1) {
        (v(0), B(0, 0 bits))
      } else if (n == 2) {
        (v(1) || v(0), (!v(1)).asBits)
      } else {
        val half        = n / 2
        val (hiA, hiZ)  = clzPow2(v(n - 1 downto half))
        val (loA, loZ)  = clzPow2(v(half - 1 downto 0))
        val anyOne      = hiA || loA
        val zBits       = Mux(hiA, False ## hiZ, True ## loZ)
        (anyOne, zBits)
      }
    }

    // Place x in the MSB positions of a power-of-2 vector (LSB zero-padded)
    val padded = if (p2 == w) x.asBits else (x.asBits ## B(0, p2 - w bits))
    val (anyOne, zBits) = clzPow2(padded)
    Mux(anyOne, zBits.asUInt.resize(resW bits), U(w, resW bits))
  }

  /** 2-stage zero-adder 36-bit CLZ: Stage 1 packs 5 byte-aligned chunks (2 LUT levels). */
  case class Clz36Stage1() extends Bundle {
    val any = Bits(5 bits) // bit 0=top[35:28], 1=[27:20], 2=[19:12], 3=[11:4], 4=[3:0]
    val lz0 = UInt(3 bits)
    val lz1 = UInt(3 bits)
    val lz2 = UInt(3 bits)
    val lz3 = UInt(3 bits)
    val lz4 = UInt(2 bits)
  }

  def clz36Stage1(x: UInt): Clz36Stage1 = {
    require(x.getWidth == 36, s"clz36Stage1 expects 36-bit UInt, got ${x.getWidth}")
    val r  = Clz36Stage1()
    val c0 = x(35 downto 28)
    val c1 = x(27 downto 20)
    val c2 = x(19 downto 12)
    val c3 = x(11 downto 4)
    val c4 = x(3 downto 0)
    r.any := c4.orR ## c3.orR ## c2.orR ## c1.orR ## c0.orR
    r.lz0 := clzUInt(c0)(2 downto 0)
    r.lz1 := clzUInt(c1)(2 downto 0)
    r.lz2 := clzUInt(c2)(2 downto 0)
    r.lz3 := clzUInt(c3)(2 downto 0)
    r.lz4 := clzUInt(c4)(1 downto 0)
    r
  }

  /** 2-stage zero-adder 36-bit CLZ: Stage 2 priority-concatenates 3-bit chunk index + local LZ (2 LUT levels). */
  def clz36Stage2(s: Clz36Stage1): UInt = {
    val res = UInt(6 bits)
    when(s.any(0)) {
      res := U(0, 3 bits) @@ s.lz0
    } elsewhen (s.any(1)) {
      res := U(1, 3 bits) @@ s.lz1
    } elsewhen (s.any(2)) {
      res := U(2, 3 bits) @@ s.lz2
    } elsewhen (s.any(3)) {
      res := U(3, 3 bits) @@ s.lz3
    } elsewhen (s.any(4)) {
      res := U(4, 3 bits) @@ (False ## s.lz4).asUInt
    } otherwise {
      res := U(36, 6 bits)
    }
    res
  }

  /** Pack 36-bit unsigned power into 18-bit E6M12 using a pre-computed CLZ (for pipelining). */
  def packE6m12FromLz(u36: UInt, lz: UInt): UInt = {
    require(u36.getWidth == 36, s"packE6m12FromLz expects 36-bit UInt, got ${u36.getWidth}")
    val msb   = (U(35, 6 bits) - lz.resize(6 bits)).resize(6 bits)
    val exp   = (msb - U(11, 6 bits)).resize(6 bits) // 1..24
    val shift = exp(4 downto 0) // 0..24
    val mant  = (u36 >> shift)(11 downto 0)
    val sub   = u36(35 downto 12) === 0
    Mux(sub, u36(17 downto 0), exp @@ mant)
  }

  /** Pack 36-bit unsigned power into 18-bit E6M12 floating format (exact match to fixed_point.py). */
  def packE6m12(u36: UInt): UInt = {
    require(u36.getWidth == 36, s"packE6m12 expects 36-bit UInt, got ${u36.getWidth}")
    packE6m12FromLz(u36, clzUInt(u36))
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

  /** 0-DSP exact 9x8 unsigned LUT shift-add multiplier (prevents vendor DSP inference on tiny PWL interp). */
  def mul9x8Lut(a9: UInt, b8: UInt): UInt = {
    require(a9.getWidth == 9 && b8.getWidth == 8, s"mul9x8Lut expects (9,8), got (${a9.getWidth},${b8.getWidth})")
    val terms = (0 until 8).map(bit => Mux(b8(bit), a9.resize(17 bits) |<< bit, U(0, 17 bits)))
    val s0    = (terms(0) + terms(1)) + (terms(2) + terms(3))
    val s1    = (terms(4) + terms(5)) + (terms(6) + terms(7))
    s0 + s1
  }

  /** Finish pwlLog2Q8_8 from pre-extracted (isZero, k, y0, diff, sub) using 0 DSPs. */
  def pwlLog2Finish(isZero: Bool, k: UInt, y0: UInt, diff: UInt, sub: UInt): SInt = {
    val interpSum = mul9x8Lut(diff, sub) + U(128, 17 bits)
    val interp    = interpSum(16 downto 8) // 9 bits
    val fracQ012  = (y0 + interp.resize(13 bits)).resize(14 bits)
    val fracQ08   = roundConvergentShift(fracQ012.intoSInt, 4) // 11b signed
    val log2Val   = ((k.intoSInt.resize(16 bits) |<< 8) + fracQ08.resize(16 bits)).resize(16 bits)
    Mux(isZero, S(-32767, 16 bits), log2Val)
  }

  /** 16-segment piecewise-linear log2(u) in signed Q8.8 (exact match to pwl_log2_q8_8, 0 DSPs). */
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
    pwlLog2Finish(u === 0, k, lutY0(seg), lutDiff(seg), sub)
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

  /** 0-DSP 2-cycle/bit pipelined fractional restoring divider: computes floor((num << fracBits) / den)
  * assuming num < den (or clamps to maxOut when num >= den).
  * Registers inputs on `start`, checks `num >= den` in sCheck, then runs 2-cycle sub/commit per bit
  * so 37-bit division closes 128+ MHz on Lattice ECP5 -6.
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

  // 0=IDLE, 1=CHECK1(compare), 2=CHECK2(branch), 3=SUB(trial-den), 4=COMMIT
  val state   = RegInit(U(0, 3 bits))
  val doneReg = RegInit(False)
  doneReg := False

  val bootCd = FixedPointOps.bootClockDomain(clockDomain)
  val bootArea = new ClockingArea(bootCd) {
    val cntReg      = RegInit(U(0, log2Up(fracBits + 1) bits))
    val remReg      = RegInit(U(0, width + 1 bits))
    val denReg      = RegInit(U(0, width + 1 bits))
    val denZeroReg  = RegInit(False)
    val remGeDenReg = RegInit(False)
    val trialReg    = RegInit(U(0, width + 1 bits))
    val diffReg     = RegInit(S(0, width + 2 bits))
    val quotReg     = RegInit(U(0, fracBits bits))
  }

  switch(state) {
    is(U(0, 3 bits)) {
      when(io.start) {
        bootArea.cntReg  := U(0, log2Up(fracBits + 1) bits)
        bootArea.remReg  := io.num.resized
        bootArea.denReg  := io.den.resized
        bootArea.quotReg := U(0, fracBits bits)
        state            := U(1, 3 bits)
      }
    }
    is(U(1, 3 bits)) {
      bootArea.denZeroReg  := (bootArea.denReg === 0)
      bootArea.remGeDenReg := (bootArea.remReg >= bootArea.denReg)
      state                := U(2, 3 bits)
    }
    is(U(2, 3 bits)) {
      when(bootArea.denZeroReg) {
        bootArea.quotReg := U(0, fracBits bits)
        doneReg          := True
        state            := U(0, 3 bits)
      } elsewhen (bootArea.remGeDenReg) {
        bootArea.quotReg := U((BigInt(1) << fracBits) - 1, fracBits bits)
        doneReg          := True
        state            := U(0, 3 bits)
      } otherwise {
        state := U(3, 3 bits)
      }
    }
    is(U(3, 3 bits)) {
      val trial = (bootArea.remReg(width - 1 downto 0) ## False).asUInt // rem << 1
      bootArea.trialReg := trial
      bootArea.diffReg  := trial.intoSInt - bootArea.denReg.intoSInt
      state             := U(4, 3 bits)
    }
    default {
      val ge = !bootArea.diffReg.msb
      bootArea.remReg  := Mux(ge, bootArea.diffReg(width downto 0).asUInt, bootArea.trialReg)
      bootArea.quotReg := (bootArea.quotReg(fracBits - 2 downto 0) ## ge).asUInt
      when(bootArea.cntReg === U(fracBits - 1, log2Up(fracBits + 1) bits)) {
        state   := U(0, 3 bits)
        doneReg := True
      } otherwise {
        bootArea.cntReg := bootArea.cntReg + 1
        state           := U(3, 3 bits)
      }
    }
  }

  io.busy := (state =/= U(0, 3 bits))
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
