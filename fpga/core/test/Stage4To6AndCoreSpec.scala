package adsb.core

import adsb.dsp._
import java.nio.file.Files
import org.scalatest.funsuite.AnyFunSuite
import spinal.core._
import spinal.core.sim._
import scala.collection.mutable.ArrayBuffer
import scala.util.Random

class Stage4To6AndCoreSpec extends AnyFunSuite {

  private def makeSimCfg =
    SimConfig.addSimulatorFlag("-Wno-fatal").withConfig(AdsbSpinalConfig("simWorkspace"))

  // Mode-S CRC-24 encode helper (88-bit message -> valid 112-bit BigInt)
  private def encodeModes112(msg88: BigInt): BigInt = {
    val shifted = msg88 << 24
    var state   = 0
    for (shift <- 111 to 0 by -1) {
      val bit = if (shifted.testBit(shift)) 1 else 0
      state = RomGenerator.crc24LfsrStep(state, bit)
    }
    shifted | BigInt(state)
  }

  // Synthesize an 8 Msps Mode-S Extended Squitter burst with windowed-sinc fractional delay (matching synth.py)
  private def addModesBurst(
      iqRe: Array[Double],
      iqIm: Array[Double],
      payload112: BigInt,
      toaPayloadSamples: Double,
      freqHz: Double,
      amp: Double,
      phaseRad: Double,
  ): Unit = {
    val fs      = 8000000.0
    val tInt    = Math.floor(toaPayloadSamples + 0.5).toInt
    val frac    = toaPayloadSamples - tInt
    val halfLen = 8
    val bwNorm  = 0.45

    def sinc(x: Double): Double = if (Math.abs(x) < 1e-12) 1.0 else Math.sin(Math.PI * x) / (Math.PI * x)
    // Hann-windowed sinc fractional-delay kernel
    val kRaw = Array.tabulate(2 * halfLen + 1) { idx =>
      val k   = idx - halfLen
      val x   = k.toDouble - frac
      val win = 0.5 * (1.0 - Math.cos(2.0 * Math.PI * idx / (2 * halfLen)))
      sinc(2.0 * bwNorm * x) * win
    }
    val kSum   = kRaw.sum
    val kernel = kRaw.map(_ / kSum)

    val totalInt = 64 + 896
    val envRaw   = Array.fill(totalInt + 2 * halfLen)(0.0)
    for (slot <- Seq(0, 2, 7, 9); c <- 0 until 4) envRaw(halfLen + 4 * slot + c) = 1.0
    for (bitIdx <- 0 until 112) {
      val b = payload112.testBit(111 - bitIdx)
      val o = halfLen + 64 + 8 * bitIdx + (if (b) 0 else 4)
      for (c <- 0 until 4) envRaw(o + c) = 1.0
    }

    val bufOrigin = tInt - 64 - halfLen
    for (i <- envRaw.indices) {
      val n = bufOrigin + i
      if (n >= 0 && n < iqRe.length) {
        var acc = 0.0
        for (j <- kernel.indices) {
          val src = i + halfLen - j
          if (src >= 0 && src < envRaw.length) acc += envRaw(src) * kernel(j)
        }
        val env = amp * acc
        val ang = 2.0 * Math.PI * freqHz * n.toDouble / fs + phaseRad
        iqRe(n) += env * Math.cos(ang)
        iqIm(n) += env * Math.sin(ang)
      }
    }
  }

  test("Cuckoo2SlotCorrector hardware BlackBox resolves all 6,328 valid syndromes and rejects 100k negatives") {
    val romDir = Files.createTempDirectory("adsb_cuckoo_hw_test")
    RomGenerator.exportAll(romDir)
    val cfg = AdsbRxConfig(romDir = romDir.toAbsolutePath.toString)

    makeSimCfg.compile(new Cuckoo2SlotCorrector(cfg)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)
      dut.io.inValid #= false
      dut.io.syndrome #= 0
      dut.clockDomain.waitSampling(3)

      val syns1    = RomGenerator.singleBitSyndromes
      val validAll = ArrayBuffer.empty[(Int, Int, Int)]
      val validSet = scala.collection.mutable.HashSet.empty[Int]
      for (i <- 0 until 112) {
        val s = syns1(i)
        validAll += ((s, i, RomGenerator.EmptyPos))
        validSet += s
      }
      for (i <- 0 until 112; j <- (i + 1) until 112) {
        val s = syns1(i) ^ syns1(j)
        validAll += ((s, i, j))
        validSet += s
      }

      // 1. Stream all 6,328 valid syndromes back-to-back (2-cycle pipeline latency)
      val lat = dut.lookupLatency
      for (idx <- 0 until (validAll.size + lat)) {
        if (idx < validAll.size) {
          dut.io.inValid #= true
          dut.io.syndrome #= validAll(idx)._1
        } else {
          dut.io.inValid #= false
          dut.io.syndrome #= 0
        }
        dut.clockDomain.waitSampling()
        if (idx >= lat) {
          val (s, expP1, expP2) = validAll(idx - lat)
          assert(dut.io.hit.toBoolean, f"Missed valid syndrome 0x$s%06x ($expP1, $expP2)")
          assert(dut.io.pos1.toInt == expP1, f"pos1 mismatch for 0x$s%06x: got ${dut.io.pos1.toInt} != $expP1")
          assert(dut.io.pos2.toInt == expP2, f"pos2 mismatch for 0x$s%06x: got ${dut.io.pos2.toInt} != $expP2")
        }
      }

      // 2. Stream 100,000 random negative syndromes + 0 (must produce 0 false hits!)
      val rng  = new Random(777)
      val negs = ArrayBuffer[Int](0)
      while (negs.size < 100001) {
        val s = rng.nextInt(1 << 24)
        if (s != 0 && !validSet.contains(s)) negs += s
      }
      for (idx <- 0 until (negs.size + lat)) {
        if (idx < negs.size) {
          dut.io.inValid #= true
          dut.io.syndrome #= negs(idx)
        } else {
          dut.io.inValid #= false
          dut.io.syndrome #= 0
        }
        dut.clockDomain.waitSampling()
        if (idx >= lat) {
          assert(!dut.io.hit.toBoolean, f"False positive hit on negative syndrome 0x${negs(idx - lat)}%06x")
        }
      }
    }
  }

  test("AdsbRxCore end-to-end DF17/DF18 decode, subsample TOA, freq, C/N0 & AXI4-Lite CSR") {
    val romDir = Files.createTempDirectory("adsb_core_smoke")
    RomGenerator.exportAll(romDir)
    val cfg = AdsbRxConfig(ringDepth = 8192, romDir = romDir.toAbsolutePath.toString)

    makeSimCfg.compile(new AdsbRxCore(cfg)).doSim { dut =>
      dut.clockDomain.forkStimulus(8)

      // Initialize inputs
      dut.io.s_axis_iq_tdata #= 0
      dut.io.s_axis_iq_tvalid #= false
      dut.io.m_axis_frame_tready #= true

      dut.io.s_axil_ctrl.awaddr #= 0
      dut.io.s_axil_ctrl.awvalid #= false
      dut.io.s_axil_ctrl.wdata #= 0
      dut.io.s_axil_ctrl.wstrb #= 0xf
      dut.io.s_axil_ctrl.wvalid #= false
      dut.io.s_axil_ctrl.bready #= true
      dut.io.s_axil_ctrl.araddr #= 0
      dut.io.s_axil_ctrl.arvalid #= false
      dut.io.s_axil_ctrl.rready #= true
      dut.clockDomain.waitSampling(5)

      def axilRead(addr: Int): Long = {
        dut.io.s_axil_ctrl.araddr #= addr
        dut.io.s_axil_ctrl.arvalid #= true
        dut.clockDomain.waitSamplingWhere(dut.io.s_axil_ctrl.arready.toBoolean)
        dut.io.s_axil_ctrl.arvalid #= false
        dut.clockDomain.waitSamplingWhere(dut.io.s_axil_ctrl.rvalid.toBoolean)
        val v = dut.io.s_axil_ctrl.rdata.toLong & 0xffffffffL
        dut.clockDomain.waitSampling()
        v
      }

      def axilWrite(addr: Int, data: Long): Unit = {
        dut.io.s_axil_ctrl.awaddr #= addr
        dut.io.s_axil_ctrl.awvalid #= true
        dut.io.s_axil_ctrl.wdata #= data
        dut.io.s_axil_ctrl.wstrb #= 0xf
        dut.io.s_axil_ctrl.wvalid #= true
        dut.clockDomain.waitSamplingWhere(dut.io.s_axil_ctrl.awready.toBoolean && dut.io.s_axil_ctrl.wready.toBoolean)
        dut.io.s_axil_ctrl.awvalid #= false
        dut.io.s_axil_ctrl.wvalid #= false
        dut.clockDomain.waitSamplingWhere(dut.io.s_axil_ctrl.bvalid.toBoolean)
        dut.clockDomain.waitSampling()
      }

      // 1. Verify AXI4-Lite CSR BUILD_ID & read/write round-trip
      assert(axilRead(0x7c) == 0x41445342L, "BUILD_ID mismatch!")
      val origCtrl = axilRead(0x00)
      assert((origCtrl & 0x7fL) == 0x7fL, s"Unexpected default CTRL=0x${origCtrl.toHexString}")
      axilWrite(0x18, 0x00123456L)
      assert(axilRead(0x18) == 0x00123456L)
      axilWrite(0x18, 0L)

      // 2. Synthesize 2 Mode-S Extended Squitter bursts (DF17 & DF18) at -55 dBFS noise
      // Noise RMS per I/Q component for -55 dBFS total complex noise:
      // P_noise = 10^(-55/10) = 3.162e-6 -> sigma_iq = sqrt(P/2) * 32767 = 41.2 LSBs
      val rng   = new Random(2026)
      val nSamp = 128 * 90 // 11,520 samples (1.44 ms)
      val iqRe  = Array.fill(nSamp)(rng.nextGaussian() * 41.2)
      val iqIm  = Array.fill(nSamp)(rng.nextGaussian() * 41.2)

      // Valid DF17 (TC=11 airborne pos) and DF18 (CF=0, TC=19 airborne vel)
      val pay1 = encodeModes112((BigInt(0x8d4840d6L) << 56) | BigInt("58b98382c324a4", 16))
      val pay2 = encodeModes112((BigInt(0x90abcdefL) << 56) | BigInt("99112233445566", 16))
      val toa1 = 2400.3
      val f1   = 252400.0
      val toa2 = 6800.7
      val f2   = -413200.0

      // C_avg/N0 = 78 dB-Hz -> pulse amp A = sqrt(2 * P_noise * (10^7.8 / 8e6)) * 32767
      // P_avg = A^2 / 2, N0 = P_noise / fs -> A = sqrt(2 * 10^(7.8) / 8e6 * 2 * 41.2^2)
      val amp78 = Math.sqrt(2.0 * Math.pow(10.0, 7.8) / 8000000.0 * (2.0 * 41.2 * 41.2))
      addModesBurst(iqRe, iqIm, pay1, toa1, f1, amp78, phaseRad = 0.7)
      addModesBurst(iqRe, iqIm, pay2, toa2, f2, amp78, phaseRad = -2.1)

      // Collect 8-beat frames on m_axis_frame
      val frames = ArrayBuffer.empty[Array[Long]]
      val curBeats = ArrayBuffer.empty[Long]

      def pollOut(): Unit = {
        if (dut.io.m_axis_frame_tvalid.toBoolean && dut.io.m_axis_frame_tready.toBoolean) {
          curBeats += (dut.io.m_axis_frame_tdata.toLong & 0xffffffffL)
          if (dut.io.m_axis_frame_tlast.toBoolean) {
            assert(curBeats.size == 8, s"Expected 8 beats, got ${curBeats.size}")
            frames += curBeats.toArray
            curBeats.clear()
          }
        }
      }

      // Stream IQ at exact real-time rate: 1 sample every 16 aclk cycles (128 MHz / 8 Msps)
      for (n <- 0 until nSamp) {
        val re16 = RomGenerator.satSignedLong(Math.round(iqRe(n)), 16).toInt & 0xffff
        val im16 = RomGenerator.satSignedLong(Math.round(iqIm(n)), 16).toInt & 0xffff
        val word = (im16.toLong << 16) | re16.toLong
        dut.io.s_axis_iq_tdata #= word
        dut.io.s_axis_iq_tvalid #= true
        dut.clockDomain.waitSampling()
        assert(dut.io.s_axis_iq_tready.toBoolean, s"Backpressured at sample $n!")
        pollOut()
        dut.io.s_axis_iq_tvalid #= false
        for (_ <- 1 until 16) {
          dut.clockDomain.waitSampling()
          pollOut()
        }
      }
      // Drain tail
      for (_ <- 0 until 4000) {
        dut.clockDomain.waitSampling()
        pollOut()
      }

      assert(frames.size == 2, s"Expected 2 decoded frames, got ${frames.size}")

      def unpackFrame(b: Array[Long]): (BigInt, Int, Int, Double, Double, Double) = {
        val pay   = (BigInt(b(0)) << 80) | (BigInt(b(1)) << 48) | (BigInt(b(2)) << 16) | BigInt((b(3) >>> 16) & 0xffffL)
        val flags = (b(3) & 0xffffL).toInt
        val errB  = flags & 0x3
        val df    = (flags >>> 2) & 0x1f
        val toaU  = (BigInt(b(4)) << 32) | BigInt(b(5))
        val toaS  = toaU.toDouble / 65536.0
        val fRaw  = b(6).toInt // signed 32-bit
        val fHz   = (fRaw.toDouble / (1L << 31)) * 8000000.0
        val cn0R  = ((b(7) >>> 16) & 0xffffL).toShort.toInt
        val cn0Db = cn0R.toDouble / 256.0
        (pay, errB, df, toaS, fHz, cn0Db)
      }

      val (p1Got, e1, df1, t1Got, f1Got, c1Got) = unpackFrame(frames(0))
      val (p2Got, e2, df2, t2Got, f2Got, c2Got) = unpackFrame(frames(1))

      assert(p1Got == pay1, f"Frame 1 payload mismatch: ${p1Got.toString(16)} != ${pay1.toString(16)}")
      assert(p2Got == pay2, f"Frame 2 payload mismatch: ${p2Got.toString(16)} != ${pay2.toString(16)}")
      assert(df1 == 17 && e1 == 0)
      assert(df2 == 18 && e2 == 0)
      assert(Math.abs((t1Got - toa1) * 125.0) < 25.0, s"TOA1 err: got=$t1Got true=$toa1")
      assert(Math.abs((t2Got - toa2) * 125.0) < 25.0, s"TOA2 err: got=$t2Got true=$toa2")
      assert(Math.abs(f1Got - f1) < 200.0, s"Freq1 err: got=$f1Got true=$f1")
      assert(Math.abs(f2Got - f2) < 200.0, s"Freq2 err: got=$f2Got true=$f2")
      assert(Math.abs(c1Got - 78.0) < 1.0, s"CN0_1 err: got=$c1Got vs 78.0")
      assert(Math.abs(c2Got - 78.0) < 1.0, s"CN0_2 err: got=$c2Got vs 78.0")

      // 3. Verify CSR counters
      assert(axilRead(0x38) == 2L, "STAT_FRAMES_OUT != 2")
      assert(axilRead(0x2c) == 0L, "STAT_DROP_FIFO != 0")
      assert(axilRead(0x30) == 0L, "STAT_DROP_STALE != 0")
      assert(axilRead(0x34) == 0L, "STAT_RING_OVR != 0")
      assert(axilRead(0x3c) == 0L, "STAT_FRAME_DROP != 0")
      assert(axilRead(0x40) == nSamp.toLong, "SAMPLE_CNT_LO mismatch")
    }
  }
}
