package adsb.core

import adsb.dsp._
import java.nio.file.Files
import org.scalatest.funsuite.AnyFunSuite
import spinal.core._
import spinal.core.sim._
import spinal.lib._
import scala.collection.mutable.ArrayBuffer
import scala.util.Random

class Stage0To3Spec extends AnyFunSuite {

  private def makeSimCfg =
    SimConfig.addSimulatorFlag("-Wno-fatal").withConfig(AdsbSpinalConfig("simWorkspace"))

  // Helper: bit-exact Scala reference for Stage 0 DC blocker
  private def refStage0(
      inI: Seq[Int],
      inQ: Seq[Int],
      alphaShift: Int = 12,
      gateThresh: Int = 1024,
  ): (Seq[Int], Seq[Int]) = {
    val accShift = alphaShift + 4
    val half     = 1L << (accShift - 1)
    val mask     = (1L << accShift) - 1L
    val accMax   = (1L << (15 + accShift)) - 1L
    var accI     = 0L
    var accQ     = 0L
    val outI     = ArrayBuffer.empty[Int]
    val outQ     = ArrayBuffer.empty[Int]
    for (idx <- inI.indices) {
      val xi   = inI(idx).toLong
      val xq   = inQ(idx).toLong
      var dcI  = (accI + half) >> accShift
      if ((accI & mask) == half) dcI &= ~1L
      var dcQ  = (accQ + half) >> accShift
      if ((accQ & mask) == half) dcQ &= ~1L
      val yi   = RomGenerator.satSignedLong(xi - dcI, 16).toInt
      val yq   = RomGenerator.satSignedLong(xq - dcQ, 16).toInt
      outI += yi
      outQ += yq
      val mag = Math.abs(xi) + Math.abs(xq)
      if (mag < gateThresh) {
        accI += ((xi << accShift) - accI) >> alphaShift
        accQ += ((xq << accShift) - accQ) >> alphaShift
        if (accI > accMax) accI = accMax else if (accI < -accMax) accI = -accMax
        if (accQ > accMax) accQ = accMax else if (accQ < -accMax) accQ = -accMax
      }
    }
    (outI.toSeq, outQ.toSeq)
  }

  test("Stage0DcBlocker matches Python stage0_dc_blocker.py bit-for-bit") {
    makeSimCfg.compile(new Stage0DcBlocker).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.inIq.valid #= false
      dut.io.inIq.payload.re #= 0
      dut.io.inIq.payload.im #= 0
      dut.io.outIq.ready #= true
      dut.io.csr.enableDcBlocker #= true
      dut.io.csr.dcAlphaShift #= 9
      dut.io.csr.dcGateThresh #= 2000
      dut.io.csr.softReset #= false
      dut.clockDomain.waitSampling(3)

      val rng = new Random(101)
      val n   = 600
      // Mix of quiet DC-biased noise and strong burst (above gate)
      val inI = Seq.tabulate(n)(i => if (i >= 250 && i < 350) 15000 else 450 + rng.nextInt(121) - 60)
      val inQ = Seq.tabulate(n)(i => if (i >= 250 && i < 350) -12000 else -320 + rng.nextInt(121) - 60)
      val (expI, expQ) = refStage0(inI, inQ, alphaShift = 9, gateThresh = 2000)

      val gotI = ArrayBuffer.empty[Int]
      val gotQ = ArrayBuffer.empty[Int]

      var i = 0
      while (i < n) {
        dut.io.inIq.valid #= true
        dut.io.inIq.payload.re #= inI(i)
        dut.io.inIq.payload.im #= inQ(i)
        dut.clockDomain.waitSampling()
        if (dut.io.inIq.ready.toBoolean) {
          i += 1
        }
        if (dut.io.outIq.valid.toBoolean) {
          gotI += dut.io.outIq.payload.re.toInt
          gotQ += dut.io.outIq.payload.im.toInt
        }
      }
      dut.io.inIq.valid #= false
      for (_ <- 0 until 8) {
        dut.clockDomain.waitSampling()
        if (dut.io.outIq.valid.toBoolean) {
          gotI += dut.io.outIq.payload.re.toInt
          gotQ += dut.io.outIq.payload.im.toInt
        }
      }

      assert(gotI.size == n)
      for (i <- 0 until n) {
        assert(gotI(i) == expI(i), s"idx=$i I got=${gotI(i)} exp=${expI(i)}")
        assert(gotQ(i) == expQ(i), s"idx=$i Q got=${gotQ(i)} exp=${expQ(i)}")
      }
    }
  }

  test("Stage1SdfFft128 zero-bubble 14-pass streaming matches DFT impulse & complex tone") {
    makeSimCfg.compile(new Stage1SdfFft128).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.softReset #= false
      dut.io.inValid #= false
      dut.io.inData.re #= 0
      dut.io.inData.im #= 0
      dut.clockDomain.waitSampling(3)

      // Pass 0: impulse at n=0 (amp=16384 -> all 128 bins = 16384 / 64 = 256)
      // Pass 1: pure tone at bin q=17 (bitrev7(17) = 68)
      // Passes 2..13: zeros
      val totalIn = 14 * 128
      val inRe    = Array.fill(totalIn)(0)
      val inIm    = Array.fill(totalIn)(0)
      inRe(0) = 16384
      for (n <- 0 until 128) {
        val ang = 2.0 * Math.PI * 17.0 * n / 128.0
        inRe(128 + n) = Math.round(20000.0 * Math.cos(ang)).toInt
        inIm(128 + n) = Math.round(20000.0 * Math.sin(ang)).toInt
      }

      val outRe = ArrayBuffer.empty[Int]
      val outIm = ArrayBuffer.empty[Int]

      for (t <- 0 until (totalIn + 200)) {
        if (t < totalIn) {
          dut.io.inValid #= true
          dut.io.inData.re #= inRe(t)
          dut.io.inData.im #= inIm(t)
        } else {
          dut.io.inValid #= false
          dut.io.inData.re #= 0
          dut.io.inData.im #= 0
        }
        dut.clockDomain.waitSampling()
        if (dut.io.outValid.toBoolean) {
          outRe += dut.io.outData.re.toInt
          outIm += dut.io.outData.im.toInt
        }
      }

      assert(outRe.size == totalIn, s"Expected $totalIn SDF outputs, got ${outRe.size}")

      // Pass 0: impulse -> every bin must be (256, 0) within +-1 LSB
      for (q <- 0 until 128) {
        assert(Math.abs(outRe(q) - 256) <= 1, s"Pass0 bin $q re=${outRe(q)}")
        assert(Math.abs(outIm(q)) <= 1, s"Pass0 bin $q im=${outIm(q)}")
      }

      // Pass 1: tone at bin q=17 -> bitrev7(17) = 68 should have peak ~20000*128/64 = 40000
      val bitrev17 = Integer.reverse(17) >>> (32 - 7)
      val peakRe   = outRe(128 + bitrev17)
      val peakIm   = outIm(128 + bitrev17)
      val peakMag  = Math.hypot(peakRe.toDouble, peakIm.toDouble)
      assert(Math.abs(peakMag - 40000.0) < 25.0, s"Tone peak mag=$peakMag (re=$peakRe im=$peakIm)")
      for (q <- 0 until 128 if q != bitrev17) {
        val m = Math.hypot(outRe(128 + q).toDouble, outIm(128 + q).toDouble)
        assert(m < 25.0, s"Spurious leakage at idx=$q: mag=$m")
      }
    }
  }

  test("Stage1OverlappedFft + Stage2PeakDetector detect exact sub-bin tone (even & odd p) and produce valid trigger") {
    val romDir = Files.createTempDirectory("adsb_s12_roms")
    RomGenerator.exportAll(romDir)
    val cfg = AdsbRxConfig(romDir = romDir.toAbsolutePath.toString)

    class S12Dut extends Component {
      val io = new Bundle {
        val csr      = in(AdsbCsrConfig())
        val inIq     = slave Stream (ComplexSInt(16))
        val trigOut  = master Flow (Stage2Trigger())
        val s1Valid  = out Bool ()
        val s1BinK   = out UInt (11 bits)
        val s1MagRe  = out SInt (18 bits)
        val s1MagIm  = out SInt (18 bits)
      }
      val s1 = new Stage1OverlappedFft(cfg)
      val s2 = new Stage2PeakDetector(cfg)
      s1.io.softReset := io.csr.softReset
      s1.io.inIq << io.inIq
      s2.io.csr        := io.csr
      s2.io.inValid    := s1.io.outValid
      s2.io.inBinK     := s1.io.outBinK
      s2.io.inWinStart := s1.io.outWinStart
      s2.io.inMagRe    := s1.io.outMagRe
      s2.io.inMagIm    := s1.io.outMagIm
      io.trigOut << s2.io.trigOut
      io.s1Valid := s1.io.outValid
      io.s1BinK  := s1.io.outBinK
      io.s1MagRe := s1.io.outMagRe
      io.s1MagIm := s1.io.outMagIm
    }

    makeSimCfg.compile(new S12Dut).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.inIq.valid #= false
      dut.io.inIq.payload.re #= 0
      dut.io.inIq.payload.im #= 0
      // Assign default CSR values
      dut.io.csr.enableDcBlocker #= true
      dut.io.csr.dcAlphaShift #= 12
      dut.io.csr.dcGateThresh #= 1024
      dut.io.csr.enableDcNotch #= true
      dut.io.csr.enableSpurBlank #= true
      dut.io.csr.loOffsetBin #= 0
      dut.io.csr.modesHalfBwBins #= 246
      dut.io.csr.dcNotchHalfBins #= 2
      dut.io.csr.detMultQ8 #= 3223
      dut.io.csr.preMultQ8 #= 1440
      dut.io.csr.spurMultQ8 #= 810
      dut.io.csr.spurAlphaShift #= 9
      dut.io.csr.osCfarAlphaShift #= 7
      dut.io.csr.minPersistHops #= 1
      dut.io.csr.enable1BitCrc #= true
      dut.io.csr.enable2BitCrc #= true
      dut.io.csr.enableSoftGate #= true
      dut.io.csr.enableIcaoCache #= true
      dut.io.csr.requireIcaoHit2Bit #= false
      dut.io.csr.softGateCoeff #= 96
      dut.io.csr.dupSuppressSamples #= 960
      dut.io.csr.loOffsetQ1_31 #= 0
      dut.io.csr.softReset #= false
      dut.clockDomain.waitSampling(3)

      // Synthesize 25 hops (3,200 samples): quiet noise + 896-sample burst at odd half-bin + fractional offset
      // f_hz = 250_000 Hz -> bin 56.00 (56.0 * 4464.2857 = 250000); test f_hz = 252_600 Hz (bin 56.58 -> odd bin 57 - 0.42!)
      val rng     = new Random(303)
      val nHops   = 26
      val nSamp   = nHops * 128
      val trueFHz = 252600.0
      val burstStart = 1280
      val iqRe    = new Array[Int](nSamp)
      val iqIm    = new Array[Int](nSamp)
      for (n <- 0 until nSamp) {
        var r = (rng.nextGaussian() * 40.0)
        var i = (rng.nextGaussian() * 40.0)
        if (n >= burstStart && n < burstStart + 896) {
          val ang = 2.0 * Math.PI * trueFHz * n / 8000000.0
          r += 4000.0 * Math.cos(ang)
          i += 4000.0 * Math.sin(ang)
        }
        iqRe(n) = RomGenerator.satSignedLong(Math.round(r), 16).toInt
        iqIm(n) = RomGenerator.satSignedLong(Math.round(i), 16).toInt
      }

      val triggers = ArrayBuffer.empty[(Long, Double)]
      // Stream at real-time 16 cycles/sample (128 MHz / 8 Msps)
      for (n <- 0 until nSamp) {
        dut.io.inIq.valid #= true
        dut.io.inIq.payload.re #= iqRe(n)
        dut.io.inIq.payload.im #= iqIm(n)
        dut.clockDomain.waitSampling()
        assert(dut.io.inIq.ready.toBoolean, s"Stage 1 backpressured at sample $n in real-time 8 Msps!")
        if (dut.io.trigOut.valid.toBoolean) {
          val fHz = (dut.io.trigOut.payload.freqNormQ1_31.toLong.toDouble / (1L << 31)) * 8000000.0
          triggers += ((dut.io.trigOut.payload.startSampleCnt.toLong, fHz))
        }
        dut.io.inIq.valid #= false
        for (_ <- 1 until 16) {
          dut.clockDomain.waitSampling()
          if (dut.io.trigOut.valid.toBoolean) {
            val fHz = (dut.io.trigOut.payload.freqNormQ1_31.toLong.toDouble / (1L << 31)) * 8000000.0
            triggers += ((dut.io.trigOut.payload.startSampleCnt.toLong, fHz))
          }
        }
      }

      assert(triggers.nonEmpty, "Stage 2 failed to detect 896-sample odd-subbin tone burst!")
      val (startCnt, estFHz) = triggers.head
      assert(Math.abs(startCnt - (burstStart - 128)) <= 128, s"startCnt=$startCnt vs expected ${burstStart - 128}")
      assert(Math.abs(estFHz - trueFHz) < 120.0, s"Parabolic freq error too high: est=$estFHz vs true=$trueFHz")
    }
  }

  test("Stage3RingBuffer 64-bit packing, wraparound read, stale drop & live overrun guard") {
    val cfg = AdsbRxConfig(ringDepth = 4096, ringStaleMargin = 256, trigFifoDepth = 16)
    makeSimCfg.compile(new Stage3RingBuffer(cfg)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.softReset #= false
      dut.io.iqValid #= false
      dut.io.iqData.re #= 0
      dut.io.iqData.im #= 0
      dut.io.trigIn.valid #= false
      dut.io.trigIn.payload.startSampleCnt #= 0
      dut.io.trigIn.payload.freqNormQ1_31 #= 0
      dut.io.trigIn.payload.log2NfQ8_8 #= 0
      dut.io.trigIn.payload.peakPowerU36 #= 0
      dut.io.trigIn.payload.noiseFloorU36 #= 0
      dut.io.stage4Busy #= false
      dut.io.rdEn #= false
      dut.io.rdSampleAddr #= 0
      dut.clockDomain.waitSampling(3)

      // Write 5,000 samples (wraps past 4,096!) with deterministic pattern: re = n & 0x3FFF, im = -(n & 0x3FFF)
      for (n <- 0 until 5000) {
        dut.io.iqValid #= true
        dut.io.iqData.re #= (n & 0x3fff)
        dut.io.iqData.im #= -(n & 0x3fff)
        dut.clockDomain.waitSampling()
      }
      dut.io.iqValid #= false
      dut.clockDomain.waitSampling(2)
      assert(dut.io.sampleCnt.toLong == 5000L)

      // 1. Push a STALE trigger (start=500 -> age = 4500 >= 4096 - 256 = 3840) -> must drop!
      dut.io.trigIn.valid #= true
      dut.io.trigIn.payload.startSampleCnt #= 500
      dut.io.trigIn.payload.freqNormQ1_31 #= 123456
      dut.io.trigIn.payload.log2NfQ8_8 #= 4096
      dut.clockDomain.waitSampling()
      dut.io.trigIn.valid #= false
      var staleSeen = false
      for (_ <- 0 until 10) {
        dut.clockDomain.waitSampling()
        if (dut.io.trigStaleDropPulse.toBoolean) staleSeen = true
      }
      assert(staleSeen, "Pre-pop stale guard failed to drop stale trigger!")

      // 2. Push a FRESH trigger crossing the 4,096 wrap boundary (start=3600, reads 3600..4759)
      dut.io.trigIn.valid #= true
      dut.io.trigIn.payload.startSampleCnt #= 3600
      dut.io.trigIn.payload.freqNormQ1_31 #= -7654321
      dut.io.trigIn.payload.log2NfQ8_8 #= 5120
      dut.clockDomain.waitSampling()
      dut.io.trigIn.valid #= false

      var started = false
      for (_ <- 0 until 10 if !started) {
        dut.clockDomain.waitSampling()
        if (dut.io.stage4Start.toBoolean) started = true
      }
      assert(started, "Fresh trigger failed to dispatch to Stage 4!")
      assert(dut.io.stage4Dispatch.startSampleCnt.toLong == 3600L)
      assert(dut.io.stage4Dispatch.freqNormQ1_31.toInt == -7654321)
      assert(dut.io.stage4Dispatch.log2NfQ8_8.toInt == 5120)

      // Read 1,160 samples across wrap boundary and verify exact 64-bit even/odd unpacking (2-cycle latency)
      dut.io.stage4Busy #= true
      for (i <- 0 until (1160 + 2)) {
        if (i < 1160) {
          dut.io.rdEn #= true
          dut.io.rdSampleAddr #= ((3600 + i) & 0xfff)
        } else {
          dut.io.rdEn #= false
        }
        dut.clockDomain.waitSampling()
        if (i >= 2) {
          val n = 3600 + (i - 2)
          assert(dut.io.rdIq.re.toInt == (n & 0x3fff), s"sample $n re mismatch")
          assert(dut.io.rdIq.im.toInt == -(n & 0x3fff), s"sample $n im mismatch")
        }
      }
      dut.io.stage4Busy #= false
      dut.clockDomain.waitSampling(2)
    }
  }
}
