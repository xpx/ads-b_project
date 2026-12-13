package adsb.core

import adsb.dsp.{CuckooRomBankBlackBox, RomGenerator}
import spinal.core._

/** Compile-time selectable Stage 5 CRC-24 error corrector trait (doc/fpga_architecture.md §2).
  *
  * Fixed 2-cycle pipelined lookup (1 cycle BRAM array + 1 cycle reset-free DO_REG):
  * - `inValid` + `syndrome` (24-bit) presented on cycle 0.
  * - `outValid`, `hit`, `pos1` (0..111), `pos2` (0..111 or 127=EMPTY_POS for 1-bit) returned on cycle 2.
  */
trait CrcCorrector extends Component {
  val lookupLatency: Int = 2

  val io = new Bundle {
    val inValid  = in Bool ()
    val syndrome = in Bits (24 bits)
    val hit      = out Bool ()
    val pos1     = out UInt (7 bits)
    val pos2     = out UInt (7 bits)
  }
}

/** Default Stage 5 CRC corrector: 2-Slot-Bucket Static Cuckoo ROM (2 x 2048 x 54-bit = 6 BRAM36 / 12 EBR18).
  *
  * Matches sim/golden_model/cuckoo_rom.py bit-for-bit:
  * - Bijective GF(2)^24 XOR-shift-rotate hashes h0(S), h1(S) -> (addr: 11b, tag: 13b).
  * - 4-slot parallel tag match across T0 and T1 -> zero false tag collisions possible.
  * - Zero async resets; datapath registers are reset-free for hard BRAM DO_REG packing.
  */
class Cuckoo2SlotCorrector(val cfg: AdsbRxConfig) extends CrcCorrector {
  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  private def rotl24(x: Bits, r: Int): Bits = x(23 - r downto 0) ## x(23 downto 24 - r)

  private def hash0(s: Bits): (UInt, Bits) = {
    val x1 = s ^ (B(0, 11 bits) ## s(23 downto 11))
    val x2 = x1 ^ (x1(16 downto 0) ## B(0, 7 bits))
    val x3 = rotl24(x2, 5)
    val x4 = x3 ^ (B(0, 13 bits) ## x3(23 downto 13))
    val x5 = x4 ^ B(0x5a3c91, 24 bits)
    (x5(10 downto 0).asUInt, x5(23 downto 11))
  }

  private def hash1(s: Bits): (UInt, Bits) = {
    val x1 = rotl24(s, 11)
    val x2 = x1 ^ (B(0, 9 bits) ## x1(23 downto 9))
    val x3 = x2 ^ (x2(18 downto 0) ## B(0, 5 bits))
    val x4 = rotl24(x3, 7)
    val x5 = x4 ^ (B(0, 12 bits) ## x4(23 downto 12))
    val x6 = x5 ^ B(0xa71e4d, 24 bits)
    (x6(10 downto 0).asUInt, x6(23 downto 11))
  }

  val (addr0, tag0) = hash0(io.syndrome)
  val (addr1, tag1) = hash1(io.syndrome)
  val synNonZero    = io.syndrome.orR

  val rom0 = new CuckooRomBankBlackBox(initFile = cfg.romPath("cuckoo_t0.hex"))
  val rom1 = new CuckooRomBankBlackBox(initFile = cfg.romPath("cuckoo_t1.hex"))

  rom0.io.en   := io.inValid
  rom0.io.addr := addr0
  rom1.io.en   := io.inValid
  rom1.io.addr := addr1

  // Cycle 2: Hard reset-free DO_REG output register on both 54-bit ROM banks
  val word0 = RegNext(rom0.io.dout)
  val word1 = RegNext(rom1.io.dout)

  val meta = new ClockingArea(bootCd) {
    val t0D1 = RegNext(tag0, init = B(0, 13 bits))
    val t0D2 = RegNext(t0D1, init = B(0, 13 bits))
    val t1D1 = RegNext(tag1, init = B(0, 13 bits))
    val t1D2 = RegNext(t1D1, init = B(0, 13 bits))
    val nzD1 = RegNext(synNonZero, init = False)
    val nzD2 = RegNext(nzD1, init = False)
  }

  def checkSlot(slot27: Bits, expTag: Bits): (Bool, UInt, UInt) = {
    val sTag = slot27(26 downto 14)
    val sP1  = slot27(13 downto 7).asUInt
    val sP2  = slot27(6 downto 0).asUInt
    val m    = (sP1 =/= U(RomGenerator.EmptyPos, 7 bits)) && (sTag === expTag)
    (m, sP1, sP2)
  }

  val (m00, p1_00, p2_00) = checkSlot(word0(26 downto 0), meta.t0D2)
  val (m01, p1_01, p2_01) = checkSlot(word0(53 downto 27), meta.t0D2)
  val (m10, p1_10, p2_10) = checkSlot(word1(26 downto 0), meta.t1D2)
  val (m11, p1_11, p2_11) = checkSlot(word1(53 downto 27), meta.t1D2)

  io.hit := meta.nzD2 && (m00 || m01 || m10 || m11)
  io.pos1 := Mux(m00, p1_00, Mux(m01, p1_01, Mux(m10, p1_10, p1_11)))
  io.pos2 := Mux(m00, p2_00, Mux(m01, p2_01, Mux(m10, p2_10, p2_11)))
}
