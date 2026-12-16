package adsb.dsp

import java.nio.file.Paths
import spinal.core._

/** Vendor-agnostic Simple Dual-Port Block RAM wrapper following doc/tool_flow.md §3.2:
  * - Power-of-2 depth required (eliminates out-of-bounds muxes & partial-mask inference bugs).
  * - `readUnderWrite = dontCare` (required by Yosys/ECP5, Quartus M10K/M9K, Vivado, Libero).
  * - Reset-free `DO_REG` output register (2-cycle read latency) for hard BRAM output packing.
  * - Multi-vendor attributes attached (`ram_style`, `ramstyle`, `syn_ramstyle`).
  */
class SdpBram[T <: Data](dataType: HardType[T], val depth: Int) extends Component {
  require(isPow2(depth) && depth >= 16, s"SdpBram requires power-of-2 depth >= 16, got $depth")
  val addrWidth = log2Up(depth)

  val io = new Bundle {
    val wrEn   = in Bool ()
    val wrAddr = in UInt (addrWidth bits)
    val wrData = in(dataType())
    val rdEn   = in Bool ()
    val rdAddr = in UInt (addrWidth bits)
    val rdData = out(dataType())
  }

  val mem = Mem(dataType(), depth)
  mem.addAttribute("ram_style", "block")        // Vivado & Yosys
  mem.addAttribute("ramstyle", "no_rw_check")   // Quartus M10K / M9K
  mem.addAttribute("syn_ramstyle", "block_ram") // Libero / Synplify Pro

  mem.write(
    address = io.wrAddr,
    data = io.wrData,
    enable = io.wrEn,
  )

  val rdRaw = mem.readSync(
    address = io.rdAddr,
    enable = io.rdEn,
    readUnderWrite = dontCare,
  )
  // Reset-free hard DO_REG output register (2-cycle total read latency)
  io.rdData := RegNext(rdRaw)
}

object VerilogBlackBoxPaths {
  def resolve(filename: String): String = {
    var dir = Paths.get("").toAbsolutePath.normalize()
    while (dir != null) {
      val c1 = dir.resolve("dsp").resolve("verilog").resolve(filename)
      if (c1.toFile.exists()) return c1.toAbsolutePath.normalize().toString
      val c2 = dir.resolve("hw").resolve("spinal").resolve("dsp").resolve("verilog").resolve(filename)
      if (c2.toFile.exists()) return c2.toAbsolutePath.normalize().toString
      dir = dir.getParent
    }
    Paths.get("hw", "spinal", "dsp", "verilog", filename).toAbsolutePath.normalize().toString
  }
}

/** Leaf Verilog BlackBox wrapping `rom_sdp_hex.v` ($readmemh single-port ROM). */
class RomSdpHexBlackBox(
    val addrWidth: Int,
    val dataWidth: Int,
    val initFile: String,
    val depth: Int = -1,
) extends BlackBox {
  val actualDepth = if (depth > 0) depth else (1 << addrWidth)
  setDefinitionName("rom_sdp_hex")

  addGeneric("ADDR_WIDTH", addrWidth)
  addGeneric("DATA_WIDTH", dataWidth)
  addGeneric("DEPTH", actualDepth)
  addGeneric("INIT_FILE", initFile)

  val io = new Bundle {
    val clk  = in Bool ()
    val en   = in Bool ()
    val addr = in UInt (addrWidth bits)
    val dout = out Bits (dataWidth bits)
  }

  noIoPrefix()
  mapCurrentClockDomain(clock = io.clk)
  addRTLPath(VerilogBlackBoxPaths.resolve("rom_sdp_hex.v"))
}

/** Leaf Verilog BlackBox wrapping `rom_tdp_hex.v` ($readmemh true-dual-port quarter-wave ROM). */
class RomTdpHexBlackBox(
    val addrWidth: Int,
    val dataWidth: Int,
    val initFile: String,
    val depth: Int = -1,
) extends BlackBox {
  val actualDepth = if (depth > 0) depth else (1 << addrWidth)
  setDefinitionName("rom_tdp_hex")

  addGeneric("ADDR_WIDTH", addrWidth)
  addGeneric("DATA_WIDTH", dataWidth)
  addGeneric("DEPTH", actualDepth)
  addGeneric("INIT_FILE", initFile)

  val io = new Bundle {
    val clk    = in Bool ()
    val en_a   = in Bool ()
    val addr_a = in UInt (addrWidth bits)
    val dout_a = out Bits (dataWidth bits)
    val en_b   = in Bool ()
    val addr_b = in UInt (addrWidth bits)
    val dout_b = out Bits (dataWidth bits)
  }

  noIoPrefix()
  mapCurrentClockDomain(clock = io.clk)
  addRTLPath(VerilogBlackBoxPaths.resolve("rom_tdp_hex.v"))
}

/** Leaf Verilog BlackBox wrapping `cuckoo_rom_bank.v` (2048 x 54-bit static Cuckoo ROM bank). */
class CuckooRomBankBlackBox(
    val initFile: String,
    val addrWidth: Int = 11,
    val slotBits: Int = 27,
) extends BlackBox {
  require(slotBits == 27, s"2-slot Cuckoo ROM requires slotBits == 27 (54-bit word), got $slotBits")
  val dataWidth = 2 * slotBits
  setDefinitionName("cuckoo_rom_bank")

  addGeneric("ADDR_WIDTH", addrWidth)
  addGeneric("DATA_WIDTH", dataWidth)
  addGeneric("DEPTH", 1 << addrWidth)
  addGeneric("INIT_FILE", initFile)

  val io = new Bundle {
    val clk  = in Bool ()
    val en   = in Bool ()
    val addr = in UInt (addrWidth bits)
    val dout = out Bits (dataWidth bits)
  }

  noIoPrefix()
  mapCurrentClockDomain(clock = io.clk)
  addRTLPath(VerilogBlackBoxPaths.resolve("cuckoo_rom_bank.v"))
}
