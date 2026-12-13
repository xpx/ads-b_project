package adsb.dsp

import java.nio.charset.StandardCharsets
import java.nio.file.{Files, Path}
import java.security.MessageDigest
import scala.collection.mutable

/** Deterministic ROM & coefficient generator bit-identical to sim/golden_model/export.py.
  *
  * Generates:
  * - cuckoo_t0.hex, cuckoo_t1.hex (2 x 2048 x 54-bit 2-slot Cuckoo ROMs)
  * - pretwiddle_qwave.hex (512 x 18-bit quarter-wave W_1792 ROM)
  * - nco_qwave.hex (1024 x 18-bit quarter-wave Stage 4 NCO ROM)
  * - parabolic_bias_lut.hex (33 x 16-bit Q1.15 parabolic bias-correction LUT)
  */
object RomGenerator {

  // Mode-S CRC-24 polynomial G(x) = 0x1FFF409 (without x^24 term)
  val ModesCrcPoly: Int = 0xfff409
  val Mask24: Int       = 0xffffff
  val EmptyPos: Int     = 127
  val EmptySlot: Long   = ((EmptyPos.toLong << 7) | EmptyPos.toLong)
  val NumBuckets: Int   = 2048

  def satSignedLong(x: Long, bits: Int): Long = {
    val maxVal = (1L << (bits - 1)) - 1L
    if (x > maxVal) maxVal else if (x < -maxVal) -maxVal else x
  }

  /** Round half to even (Python `round()` / NumPy `np.rint()` exact match). */
  def roundHalfToEven(x: Double): Long = {
    val r = Math.rint(x)
    r.toLong
  }

  def crc24LfsrStep(state: Int, bitIn: Int): Int = {
    val msb = (state >>> 23) & 1
    var nxt = ((state << 1) & Mask24) ^ (bitIn & 1)
    if (msb != 0) nxt ^= ModesCrcPoly
    nxt
  }

  lazy val (singleBitSyndromes: Vector[Int], crc24C112: Int) = {
    val syns = new Array[Int](112)
    var v    = 1
    for (pos <- 111 to 0 by -1) {
      syns(pos) = v
      v = crc24LfsrStep(v, 0)
    }
    (syns.toVector, v)
  }

  private def rotl24(x: Int, r: Int): Int =
    (((x << r) | (x >>> (24 - r))) & Mask24)

  def cuckooHash0(s: Int): (Int, Int) = {
    var x = s & Mask24
    x ^= (x >>> 11)
    x ^= ((x << 7) & Mask24)
    x = rotl24(x, 5)
    x ^= (x >>> 13)
    x ^= 0x5a3c91
    (x & 0x7ff, (x >>> 11) & 0x1fff)
  }

  def cuckooHash1(s: Int): (Int, Int) = {
    var x = s & Mask24
    x = rotl24(x, 11)
    x ^= (x >>> 9)
    x ^= ((x << 5) & Mask24)
    x = rotl24(x, 7)
    x ^= (x >>> 12)
    x ^= 0xa71e4d
    (x & 0x7ff, (x >>> 11) & 0x1fff)
  }

  def packSlot(tag: Int, pos1: Int, pos2: Int): Long =
    ((tag.toLong & 0x1fffL) << 14) | ((pos1.toLong & 0x7fL) << 7) | (pos2.toLong & 0x7fL)

  def unpackSlot(slot27: Long): (Int, Int, Int) =
    (((slot27 >>> 14) & 0x1fffL).toInt, ((slot27 >>> 7) & 0x7fL).toInt, (slot27 & 0x7fL).toInt)

  case class CuckooTables(t0Words: Vector[Long], t1Words: Vector[Long]) {
    def lookup(syndrome: Int): Option[(Int, Int)] = {
      val s = syndrome & Mask24
      if (s == 0) return None
      val (a0, tag0) = cuckooHash0(s)
      val w0         = t0Words(a0)
      for (shift <- Seq(0, 27)) {
        val (st, p1, p2) = unpackSlot((w0 >>> shift) & 0x7ffffffL)
        if (p1 != EmptyPos && st == tag0) return Some((p1, p2))
      }
      val (a1, tag1) = cuckooHash1(s)
      val w1         = t1Words(a1)
      for (shift <- Seq(0, 27)) {
        val (st, p1, p2) = unpackSlot((w1 >>> shift) & 0x7ffffffL)
        if (p1 != EmptyPos && st == tag1) return Some((p1, p2))
      }
      None
    }
  }

  /** Deterministic BFS shortest-augmenting-path 2-slot Cuckoo ROM builder (bit-identical to Python). */
  lazy val cuckooTables: CuckooTables = {
    case class Entry(syn: Int, pos1: Int, pos2: Int)
    val entries = mutable.ArrayBuffer.empty[Entry]
    val seen    = mutable.HashSet.empty[Int]

    for (i <- 0 until 112) {
      val s = singleBitSyndromes(i)
      require(s != 0 && !seen.contains(s))
      seen += s
      entries += Entry(s, i, EmptyPos)
    }
    for (i <- 0 until 112; j <- (i + 1) until 112) {
      val s = singleBitSyndromes(i) ^ singleBitSyndromes(j)
      require(s != 0 && !seen.contains(s))
      seen += s
      entries += Entry(s, i, j)
    }
    require(entries.size == 6328)

    val shadow = Array.fill[Option[Entry]](2, NumBuckets, 2)(None)

    def addrOf(tid: Int, syn: Int): Int =
      if (tid == 0) cuckooHash0(syn)._1 else cuckooHash1(syn)._1

    for (item <- entries) {
      val a0 = addrOf(0, item.syn)
      val a1 = addrOf(1, item.syn)

      var placed = false
      for ((tid, addr) <- Seq((0, a0), (1, a1)) if !placed) {
        if (shadow(tid)(addr)(0).isEmpty) {
          shadow(tid)(addr)(0) = Some(item)
          placed = true
        } else if (shadow(tid)(addr)(1).isEmpty) {
          shadow(tid)(addr)(1) = Some(item)
          placed = true
        }
      }

      if (!placed) {
        val parent = mutable.HashMap[(Int, Int), Option[(Int, Int, Int)]](
          (0, a0) -> None,
          (1, a1) -> None,
        )
        val q     = mutable.ArrayDeque[(Int, Int)]((0, a0), (1, a1))
        var found = Option.empty[(Int, Int, Int)]

        while (q.nonEmpty && found.isEmpty) {
          val (curTid, curAddr) = q.removeHead()
          val nxtTid            = curTid ^ 1
          val bucket            = shadow(curTid)(curAddr)
          var slotIdx           = 0
          while (slotIdx < 2 && found.isEmpty) {
            val occ     = bucket(slotIdx).get
            val nxtAddr = addrOf(nxtTid, occ.syn)
            val node    = (nxtTid, nxtAddr)
            if (!parent.contains(node)) {
              parent(node) = Some((curTid, curAddr, slotIdx))
              val nxtB = shadow(nxtTid)(nxtAddr)
              if (nxtB(0).isEmpty) {
                found = Some((nxtTid, nxtAddr, 0))
              } else if (nxtB(1).isEmpty) {
                found = Some((nxtTid, nxtAddr, 1))
              } else {
                q.append(node)
              }
            }
            slotIdx += 1
          }
        }

        val Some((initDstTid, initDstAddr, initDstSlot)) = found: @unchecked
        var dstTid  = initDstTid
        var dstAddr = initDstAddr
        var dstSlot = initDstSlot
        var done    = false
        while (!done) {
          parent((dstTid, dstAddr)) match {
            case None =>
              shadow(dstTid)(dstAddr)(dstSlot) = Some(item)
              done = true
            case Some((srcTid, srcAddr, srcSlot)) =>
              shadow(dstTid)(dstAddr)(dstSlot) = shadow(srcTid)(srcAddr)(srcSlot)
              dstTid = srcTid
              dstAddr = srcAddr
              dstSlot = srcSlot
          }
        }
      }
    }

    val t0Words = Vector.tabulate(NumBuckets) { addr =>
      val s0 = shadow(0)(addr)(0).map(e => packSlot(cuckooHash0(e.syn)._2, e.pos1, e.pos2)).getOrElse(EmptySlot)
      val s1 = shadow(0)(addr)(1).map(e => packSlot(cuckooHash0(e.syn)._2, e.pos1, e.pos2)).getOrElse(EmptySlot)
      (s1 << 27) | s0
    }
    val t1Words = Vector.tabulate(NumBuckets) { addr =>
      val s0 = shadow(1)(addr)(0).map(e => packSlot(cuckooHash1(e.syn)._2, e.pos1, e.pos2)).getOrElse(EmptySlot)
      val s1 = shadow(1)(addr)(1).map(e => packSlot(cuckooHash1(e.syn)._2, e.pos1, e.pos2)).getOrElse(EmptySlot)
      (s1 << 27) | s0
    }
    CuckooTables(t0Words, t1Words)
  }

  /** Quarter-wave 512 x 18-bit Q1.17 pre-twiddle ROM (exact match to PRETWIDDLE_QWAVE_ROM). */
  lazy val pretwiddleQwaveRom: Vector[Long] = Vector.tabulate(512) { i =>
    if (i <= 448) {
      satSignedLong(roundHalfToEven(Math.cos(2.0 * Math.PI * i / 1792.0) * (1L << 17)), 18)
    } else 0L
  }

  /** Quarter-wave 1024 x 18-bit Q1.17 Stage 4 NCO ROM (entries 0..1023; entry 1024 == 0 handled by mux). */
  lazy val ncoQwaveRom1024: Vector[Long] = Vector.tabulate(1024) { i =>
    satSignedLong(roundHalfToEven(Math.cos(2.0 * Math.PI * i / 4096.0) * (1L << 17)), 18)
  }

  /** Radix-2^2 DIF SDF twiddle ROM (W_{nStage}^{(k1 + 2*k2) * n3} in Q1.17). */
  def sdfTwiddleRom(nStage: Int): (Vector[Long], Vector[Long]) = {
    val quarter = nStage / 4
    val mults   = Array(0, 2, 1, 3)
    val re      = new Array[Long](nStage)
    val im      = new Array[Long](nStage)
    for (qIdx <- 0 until 4; n3 <- 0 until quarter) {
      val angle = -2.0 * Math.PI * (mults(qIdx) * n3) / nStage
      re(qIdx * quarter + n3) = satSignedLong(roundHalfToEven(Math.cos(angle) * (1L << 17)), 18)
      im(qIdx * quarter + n3) = satSignedLong(roundHalfToEven(Math.sin(angle) * (1L << 17)), 18)
    }
    (re.toVector, im.toVector)
  }

  /** 7-tap combine coefficients W_14^{b*p} = c - j*s in Q1.17 for b in {1, 2, 3}, p in 0..13. */
  lazy val combineCoeffs: (Vector[Vector[Long]], Vector[Vector[Long]]) = {
    val bs = Seq(1, 2, 3)
    val cMat = bs.map { b =>
      Vector.tabulate(14) { p =>
        satSignedLong(roundHalfToEven(Math.cos(2.0 * Math.PI * (b * p) / 14.0) * (1L << 17)), 18)
      }
    }.toVector
    val sMat = bs.map { b =>
      Vector.tabulate(14) { p =>
        satSignedLong(roundHalfToEven(Math.sin(2.0 * Math.PI * (b * p) / 14.0) * (1L << 17)), 18)
      }
    }.toVector
    (cMat, sMat)
  }

  /** 33-entry parabolic bias-correction LUT in Q1.15 (exact match to PARABOLIC_BIAS_LUT_Q15). */
  lazy val parabolicBiasLutQ15: Vector[Int] = {
    def sinc(x: Double): Double = if (Math.abs(x) < 1e-12) 1.0 else Math.sin(Math.PI * x) / (Math.PI * x)
    val nPts   = 4097
    val dTrue  = Array.tabulate(nPts)(i => 0.5 * i / (nPts - 1))
    val dRaw   = Array.tabulate(nPts) { i =>
      val d     = dTrue(i)
      val pm    = Math.pow(sinc((d + 1.0) * 0.5), 2)
      val p0    = Math.pow(sinc(d * 0.5), 2)
      val pp    = Math.pow(sinc((d - 1.0) * 0.5), 2)
      val denom = 2.0 * (pm - 2.0 * p0 + pp)
      if (Math.abs(denom) > 1e-12) (pm - pp) / denom else 0.0
    }
    Vector.tabulate(33) { idx =>
      val target = 0.5 * idx / 32.0
      // Monotonic linear interpolation matching np.interp(target, dRaw, dTrue)
      val interp =
        if (target <= dRaw(0)) dTrue(0)
        else if (target >= dRaw(nPts - 1)) dTrue(nPts - 1)
        else {
          var lo = 0
          var hi = nPts - 1
          while (hi - lo > 1) {
            val mid = (lo + hi) >>> 1
            if (dRaw(mid) <= target) lo = mid else hi = mid
          }
          val t = (target - dRaw(lo)) / (dRaw(hi) - dRaw(lo))
          dTrue(lo) + t * (dTrue(hi) - dTrue(lo))
        }
      roundHalfToEven(interp * (1 << 15)).toInt
    }
  }

  /** 16-iteration CORDIC atan(2^-i) constants in U28 phase units (exact match to _CORDIC_ATAN_U28). */
  lazy val cordicAtanU28: Vector[Long] = Vector.tabulate(16) { i =>
    roundHalfToEven((Math.atan(Math.pow(2.0, -i)) / (2.0 * Math.PI)) * (1L << 28))
  }

  private def writeHex(values: Seq[Long], bits: Int, path: Path): Unit = {
    val mask      = (BigInt(1) << bits) - 1
    val hexDigits = (bits + 3) / 4
    val sb        = new StringBuilder(values.size * (hexDigits + 1))
    val fmt       = s"%0${hexDigits}x\n"
    for (v <- values) {
      val masked = (BigInt(v) & mask).toLong
      sb.append(String.format(fmt, java.lang.Long.valueOf(masked)))
    }
    Files.writeString(path, sb.toString(), StandardCharsets.US_ASCII)
  }

  def sha256(path: Path): String = {
    val md     = MessageDigest.getInstance("SHA-256")
    val digest = md.digest(Files.readAllBytes(path))
    digest.map(b => f"${b & 0xff}%02x").mkString
  }

  /** Export all deterministic .hex ROM files needed by RTL BlackBoxes into `outDir`. */
  def exportAll(outDir: Path): Map[String, String] = {
    Files.createDirectories(outDir)
    val pC0  = outDir.resolve("cuckoo_t0.hex")
    val pC1  = outDir.resolve("cuckoo_t1.hex")
    val pPre = outDir.resolve("pretwiddle_qwave.hex")
    val pNco = outDir.resolve("nco_qwave.hex")
    val pPar = outDir.resolve("parabolic_bias_lut.hex")

    writeHex(cuckooTables.t0Words, 54, pC0)
    writeHex(cuckooTables.t1Words, 54, pC1)
    writeHex(pretwiddleQwaveRom, 18, pPre)
    writeHex(ncoQwaveRom1024, 18, pNco)
    writeHex(parabolicBiasLutQ15.map(_.toLong), 16, pPar)

    Seq(pC0, pC1, pPre, pNco, pPar).map(p => p.getFileName.toString -> sha256(p)).toMap
  }
}
