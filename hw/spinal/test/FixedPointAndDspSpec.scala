package adsb.dsp

import org.scalatest.funsuite.AnyFunSuite
import spinal.core._
import spinal.core.sim._
import scala.util.Random

class FixedPointAndDspSpec extends AnyFunSuite {

  private def refSatSigned(x: Long, bits: Int): Long = {
    val maxVal = (1L << (bits - 1)) - 1L
    if (x > maxVal) maxVal else if (x < -maxVal) -maxVal else x
  }

  private def refRoundConv(x: Long, shift: Int): Long = {
    if (shift <= 0) return x
    val half = 1L << (shift - 1)
    val mask = (1L << shift) - 1L
    var y    = (x + half) >> shift
    if ((x & mask) == half) y &= ~1L
    y
  }

  private def refPackE6m12(u36: Long): Long = {
    if (u36 <= 0L) return 0L
    if (u36 < 4096L) return u36
    val msb  = 63 - java.lang.Long.numberOfLeadingZeros(u36)
    val exp  = msb - 11
    val mant = (u36 >>> exp) & 0xfffL
    (exp.toLong << 12) | mant
  }

  private def refUnpackE6m12(code: Long): Long = {
    val exp  = ((code >>> 12) & 0x3fL).toInt
    val mant = code & 0xfffL
    mant << exp
  }

  private def refPwlLog2Q8_8(u: Long): Int = {
    if (u <= 0L) return -32767
    val k       = 63 - java.lang.Long.numberOfLeadingZeros(u)
    val frac12  = (if (k >= 12) (u >>> (k - 12)) else (u << (12 - k))) & 0xfffL
    val seg     = (frac12 >>> 8).toInt
    val sub     = (frac12 & 0xffL).toInt
    val y0      = FixedPointOps.pwlLog2Lut(seg)
    val y1      = FixedPointOps.pwlLog2Lut(seg + 1)
    val fracQ12 = y0 + (((y1 - y0) * sub + 128) >> 8)
    (k << 8) + refRoundConv(fracQ12.toLong, 4).toInt
  }

  private def refLog2ToDbQ8_8(log2Q8: Int): Int = {
    val prod = log2Q8.toLong * 49321L
    refSatSigned(refRoundConv(prod, 14), 16).toInt
  }

  private val simCfg = SimConfig
    .addSimulatorFlag("-Wno-fatal")
    .withConfig(
      SpinalConfig(
        defaultClockDomainFrequency = FixedFrequency(128 MHz),
        defaultConfigForClockDomains = ClockDomainConfig(
          clockEdge = RISING,
          resetKind = SYNC,
          resetActiveLevel = LOW,
        ),
      )
    )

  test("ComplexMul18 matches fixed_point.py bit-for-bit across random & boundary operands") {
    simCfg.compile(new ComplexMul18(18, 18, shift = 16, outBits = 18)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      val rng     = new Random(42)
      val max18   = (1 << 17) - 1
      val vectors = Seq(
        (0, 0, 0, 0),
        (max18, max18, max18, max18),
        (-max18, -max18, max18, -max18),
        (32767, -32767, 131071, 0),
        (1, 0, 32768, 0),
        (3, 0, 32768, 0),
        (-1, 0, 32768, 0),
        (-3, 0, 32768, 0),
      ) ++ Seq.fill(500)(
        (
          rng.nextInt(2 * max18 + 1) - max18,
          rng.nextInt(2 * max18 + 1) - max18,
          rng.nextInt(2 * max18 + 1) - max18,
          rng.nextInt(2 * max18 + 1) - max18,
        )
      )

      val expected = vectors.map { case (ar, ai, br, bi) =>
        val reFull = ar.toLong * br.toLong - ai.toLong * bi.toLong
        val imFull = ar.toLong * bi.toLong + ai.toLong * br.toLong
        (refSatSigned(refRoundConv(reFull, 16), 18), refSatSigned(refRoundConv(imFull, 16), 18))
      }

      val latency = 5
      for (i <- 0 until (vectors.size + latency)) {
        if (i < vectors.size) {
          val (ar, ai, br, bi) = vectors(i)
          dut.io.a.re #= ar
          dut.io.a.im #= ai
          dut.io.b.re #= br
          dut.io.b.im #= bi
        }
        dut.clockDomain.waitSampling()
        if (i >= latency) {
          val (expRe, expIm) = expected(i - latency)
          assert(dut.io.res.re.toLong == expRe, s"idx=${i - latency}: re=${dut.io.res.re.toLong} != $expRe")
          assert(dut.io.res.im.toLong == expIm, s"idx=${i - latency}: im=${dut.io.res.im.toLong} != $expIm")
        }
      }
    }
  }

  test("CsdMulInvSqrt2 matches csd_mul_inv_sqrt2 bit-for-bit") {
    simCfg.compile(new CsdMulInvSqrt2(18)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      val rng     = new Random(99)
      val max18   = (1 << 17) - 1
      val vectors = Seq(0, 1, -1, 2, -2, 3, -3, max18, -max18) ++
        Seq.fill(500)(rng.nextInt(2 * max18 + 1) - max18)
      val latency = 4
      for (i <- 0 until (vectors.size + latency)) {
        if (i < vectors.size) dut.io.x #= vectors(i)
        dut.clockDomain.waitSampling()
        if (i >= latency) {
          val x   = vectors(i - latency).toLong
          val exp = refSatSigned(refRoundConv(x * 92682L, 17), 18)
          assert(dut.io.res.toLong == exp, s"x=$x got=${dut.io.res.toLong} exp=$exp")
        }
      }
    }
  }

  test("FixedPointOps E6M12, PWL log2, and log2ToDb match Python bit-for-bit") {
    class OpsDut extends Component {
      val io = new Bundle {
        val u36    = in UInt (36 bits)
        val e6m12  = out UInt (18 bits)
        val unpack = out UInt (36 bits)
        val log2   = out SInt (16 bits)
        val db     = out SInt (16 bits)
      }
      io.e6m12  := FixedPointOps.packE6m12(io.u36)
      io.unpack := FixedPointOps.unpackE6m12(io.e6m12)
      io.log2   := FixedPointOps.pwlLog2Q8_8(io.u36)
      io.db     := FixedPointOps.log2ToDbQ8_8(io.log2)
    }

    simCfg.compile(new OpsDut).doSim { dut =>
      val rng  = new Random(123)
      val vals = Seq(0L, 1L, 2L, 3L, 4095L, 4096L, 4097L, 8191L, 8192L, (1L << 36) - 1L) ++
        Seq.fill(500)(math.abs(rng.nextLong()) & ((1L << 36) - 1L))
      for (u <- vals) {
        dut.io.u36 #= u
        sleep(1)
        val expCode = refPackE6m12(u)
        val expUnp  = refUnpackE6m12(expCode)
        val expLog  = refPwlLog2Q8_8(u)
        val expDb   = refLog2ToDbQ8_8(expLog)
        assert(dut.io.e6m12.toLong == expCode, s"u=$u e6m12=${dut.io.e6m12.toLong} != $expCode")
        assert(dut.io.unpack.toLong == expUnp, s"u=$u unpack=${dut.io.unpack.toLong} != $expUnp")
        assert(dut.io.log2.toInt == expLog, s"u=$u log2=${dut.io.log2.toInt} != $expLog")
        assert(dut.io.db.toInt == expDb, s"u=$u db=${dut.io.db.toInt} != $expDb")
      }
    }
  }

  test("FractionalRestoringDiv and IntegerRestoringDiv compute exact quotients") {
    simCfg.compile(new FractionalRestoringDiv(36, 15)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.start #= false
      dut.io.num   #= 0
      dut.io.den   #= 1
      dut.clockDomain.waitSampling(3)

      val cases = Seq((0L, 100L), (1L, 2L), (3L, 8L), (123456L, 987654L), (500000000L, 1000000001L))
      for ((num, den) <- cases) {
        dut.io.num   #= num
        dut.io.den   #= den
        dut.io.start #= true
        dut.clockDomain.waitSampling()
        dut.io.start #= false
        while (!dut.io.done.toBoolean) dut.clockDomain.waitSampling()
        val exp = (BigInt(num) << 15) / BigInt(den)
        assert(dut.io.quot.toBigInt == exp, s"$num/$den got=${dut.io.quot.toBigInt} exp=$exp")
      }
    }

    simCfg.compile(new IntegerRestoringDiv(26, 3)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.start #= false
      dut.io.num   #= 0
      dut.io.den   #= 7
      dut.clockDomain.waitSampling(3)

      for (num <- Seq(0L, 1L, 6L, 7L, 8L, 1234567L, 67108863L)) {
        dut.io.num   #= num
        dut.io.den   #= 7
        dut.io.start #= true
        dut.clockDomain.waitSampling()
        dut.io.start #= false
        while (!dut.io.done.toBoolean) dut.clockDomain.waitSampling()
        assert(dut.io.quot.toLong == num / 7L)
        assert(dut.io.rem.toLong == num % 7L)
      }
    }
  }
}
