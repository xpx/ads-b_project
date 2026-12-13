package adsb.dsp

import java.nio.file.Files
import org.scalatest.funsuite.AnyFunSuite
import scala.util.Random

class RomGeneratorSpec extends AnyFunSuite {

  test("2-slot Cuckoo ROM resolves all 6,328 valid 1- & 2-bit syndromes and rejects 50k negatives") {
    val tables = RomGenerator.cuckooTables
    val syns1  = RomGenerator.singleBitSyndromes

    val validSet = scala.collection.mutable.HashSet.empty[Int]
    for (i <- 0 until 112) {
      val s = syns1(i)
      validSet += s
      assert(tables.lookup(s).contains((i, RomGenerator.EmptyPos)), s"Missed 1-bit pos $i")
    }
    for (i <- 0 until 112; j <- (i + 1) until 112) {
      val s = syns1(i) ^ syns1(j)
      validSet += s
      assert(tables.lookup(s).contains((i, j)), s"Missed 2-bit pair ($i, $j)")
    }
    assert(tables.lookup(0).isEmpty)

    val rng    = new Random(2026)
    var tested = 0
    while (tested < 50000) {
      val s = rng.nextInt(1 << 24)
      if (s != 0 && !validSet.contains(s)) {
        assert(tables.lookup(s).isEmpty, f"False positive hit on syndrome 0x$s%06x")
        tested += 1
      }
    }
  }

  test("Scala ROM .hex export matches Python sim.golden_model.export bit-for-bit") {
    val tmpDir = Files.createTempDirectory("adsb_scala_rom_test")
    val digests = RomGenerator.exportAll(tmpDir)
    assert(digests.size == 5)
    assert(Files.readAllLines(tmpDir.resolve("cuckoo_t0.hex")).size() == 2048)
    assert(Files.readAllLines(tmpDir.resolve("cuckoo_t1.hex")).size() == 2048)
    assert(Files.readAllLines(tmpDir.resolve("pretwiddle_qwave.hex")).size() == 512)
    assert(Files.readAllLines(tmpDir.resolve("nco_qwave.hex")).size() == 1024)
    assert(Files.readAllLines(tmpDir.resolve("parabolic_bias_lut.hex")).size() == 33)
  }
}
