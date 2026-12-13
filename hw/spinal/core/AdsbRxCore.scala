package adsb.core

import adsb.dsp.{ComplexSInt, RomGenerator, VerilogBlackBoxPaths}
import java.nio.charset.StandardCharsets
import java.nio.file.{Files, Path, Paths, StandardCopyOption}
import java.security.MessageDigest
import spinal.core._

/** Top-Level Vendor-Agnostic ADS-B Receiver Core (Stages 0–6a + Optional AXI4-Lite CSR).
  *
  * Matches doc/fpga_architecture.md & doc/tool_flow.md §5.1:
  * - Single fabric clock `aclk` (128 MHz universal baseline) + active-low sync `aresetn` (ZERO async resets!).
  * - `s_axis_iq`: 32-bit AXI4-Stream (`tdata[15:0]` = signed 16-bit I, `tdata[31:16]` = signed 16-bit Q).
  * - `m_axis_frame`: 32-bit AXI4-Stream (8-beat / 256-bit frame with `tlast`).
  * - Optional `s_axil_ctrl`: 32-bit AXI4-Lite CSR (standalone defaults when tied idle).
  */
class AdsbRxCore(val cfg: AdsbRxConfig = AdsbRxConfig()) extends Component {
  setDefinitionName("AdsbRxCore")

  val io = new Bundle {
    // 32-bit AXI4-Stream IQ ingress (tdata[15:0]=I, tdata[31:16]=Q)
    val s_axis_iq_tdata  = in Bits (32 bits)
    val s_axis_iq_tvalid = in Bool ()
    val s_axis_iq_tready = out Bool ()

    // 32-bit AXI4-Stream 8-beat frame egress
    val m_axis_frame_tdata  = out Bits (32 bits)
    val m_axis_frame_tvalid = out Bool ()
    val m_axis_frame_tready = in Bool ()
    val m_axis_frame_tlast  = out Bool ()

    // Optional 32-bit AXI4-Lite CSR slave
    val s_axil_ctrl = if (cfg.withAxilCsr) AxilCtrlBus() else null
  }
  noIoPrefix()
  clockDomain.clock.setName("aclk")
  clockDomain.reset.setName("aresetn")

  // =========================================================================
  // CSR / Standalone Default Configuration
  // =========================================================================
  val csrCfg   = AdsbCsrConfig()
  val statusIn = AdsbStatusSignals()
  val iqOvf    = Bool()
  val trigOvf  = Bool()

  if (cfg.withAxilCsr) {
    val csrSlave = new AdsbCsrSlave(cfg)
    csrSlave.io.axil   <> io.s_axil_ctrl
    csrCfg             := csrSlave.io.csr
    csrSlave.io.status := statusIn
    iqOvf              := csrSlave.io.iqOvf
    trigOvf            := csrSlave.io.trigOvf
  } else {
    csrCfg.assignDefaults()
    iqOvf   := False
    trigOvf := False
  }

  // Dedicated per-stage registered sync reset & softReset buffers (isolates chip-wide LSR fanout)
  val stageCds = Seq.fill(7) {
    val rstN = RegNext(clockDomain.readResetWire, init = False)
    rstN.addAttribute("keep")
    ClockDomain(
      clock = clockDomain.readClockWire,
      reset = rstN,
      frequency = clockDomain.frequency,
      config = clockDomain.config,
    )
  }
  for (cd <- stageCds) {
    cd.setSynchronousWith(clockDomain)
    for (other <- stageCds if other ne cd) {
      cd.setSynchronousWith(other)
    }
  }
  def mkSoftRstBuf(): Bool = {
    val r = RegNext(csrCfg.softReset, init = False)
    r.addAttribute("keep")
    r
  }
  val srStage0 = mkSoftRstBuf()
  val srStage1 = mkSoftRstBuf()
  val srStage2 = mkSoftRstBuf()
  val srStage3 = mkSoftRstBuf()
  val srStage4 = mkSoftRstBuf()
  val srStage5 = mkSoftRstBuf()
  val srStage6 = mkSoftRstBuf()

  // =========================================================================
  // Stage 0: Gated Digital DC Blocker
  // =========================================================================
  val stage0 = new ClockingArea(stageCds(0)) {
    val inst = new Stage0DcBlocker
  }.inst
  stage0.io.csr              := csrCfg
  stage0.io.csr.softReset.allowOverride()
  stage0.io.csr.softReset    := srStage0
  stage0.io.inIq.valid       := io.s_axis_iq_tvalid
  stage0.io.inIq.payload.re  := io.s_axis_iq_tdata(15 downto 0).asSInt
  stage0.io.inIq.payload.im  := io.s_axis_iq_tdata(31 downto 16).asSInt
  io.s_axis_iq_tready        := stage0.io.inIq.ready

  // =========================================================================
  // Stage 1: Continuous 896-pt Overlapped FFT (2x Sub-Bin, 1,792 Bins)
  // =========================================================================
  val stage1 = new ClockingArea(stageCds(1)) {
    val inst = new Stage1OverlappedFft(cfg)
  }.inst
  stage1.io.softReset := srStage1
  stage1.io.inIq << stage0.io.outIq

  // =========================================================================
  // Stage 2: Masked 1D Peak Detector, CW Spur Blanker, OS-CFAR & Parabolic Freq
  // =========================================================================
  val stage2 = new ClockingArea(stageCds(2)) {
    val inst = new Stage2PeakDetector(cfg)
  }.inst
  stage2.io.csr        := csrCfg
  stage2.io.csr.softReset.allowOverride()
  stage2.io.csr.softReset := srStage2
  stage2.io.inValid    := stage1.io.outValid
  stage2.io.inBinK     := stage1.io.outBinK
  stage2.io.inWinStart := stage1.io.outWinStart
  stage2.io.inMagRe    := stage1.io.outMagRe
  stage2.io.inMagIm    := stage1.io.outMagIm

  // =========================================================================
  // Stage 3: Elastic 64-bit Packed IQ Ring Buffer & Safe 64x72 Trigger FIFO
  // =========================================================================
  val stage3 = new ClockingArea(stageCds(3)) {
    val inst = new Stage3RingBuffer(cfg)
  }.inst
  stage3.io.softReset := srStage3
  // Tap post-Stage-0 IQ stream on every accepted sample
  stage3.io.iqValid   := stage0.io.outIq.fire
  stage3.io.iqData    := stage0.io.outIq.payload
  stage3.io.trigIn << stage2.io.trigOut

  // =========================================================================
  // Stage 4: 2-Pass Coherent Mixer, Centered CORDIC Phase Sync & Manchester MF
  // =========================================================================
  val stage4 = new ClockingArea(stageCds(4)) {
    val inst = new Stage4Demod(cfg)
  }.inst
  stage4.io.softReset := srStage4
  stage4.io.abort     := stage3.io.stage4Abort
  stage4.io.start     := stage3.io.stage4Start
  stage4.io.dispatch  := stage3.io.stage4Dispatch
  stage3.io.rdEn         := stage4.io.rdEn
  stage3.io.rdSampleAddr := stage4.io.rdSampleAddr
  stage4.io.rdIq         := stage3.io.rdIq

  // =========================================================================
  // Stage 5: Overlapped Sliding CRC-24, 2-Slot Cuckoo ROM, ICAO & TOA
  // =========================================================================
  val stage5 = new ClockingArea(stageCds(5)) {
    val inst = new Stage5Decoder(cfg)
  }.inst
  stage5.io.csr         := csrCfg
  stage5.io.csr.softReset.allowOverride()
  stage5.io.csr.softReset := srStage5
  stage5.io.jobStart    := stage4.io.jobStart
  stage5.io.jobAbort    := stage4.io.jobAbort
  stage5.io.jobDispatch := stage4.io.jobDispatch
  stage5.io.mfValid     := stage4.io.mfValid
  stage5.io.mfIdx       := stage4.io.mfIdx
  stage5.io.mfM         := stage4.io.mfM
  stage5.io.mfLlr       := stage4.io.mfLlr
  stage5.io.mfSdc       := stage4.io.mfSdc
  stage5.io.pass2Done   := stage4.io.pass2Done

  // Registered cross-stage busy flag (cuts Stage4/5 -> Stage3 trigMem.CEB path; guarded by stage4StartD1 in Stage3)
  val stage4BusyReg = RegNext(stage4.io.busy || stage5.io.busy, init = False)
  stage3.io.stage4Busy := stage4BusyReg

  // =========================================================================
  // Stage 6a: Portable 256-bit (8-beat x 32-bit) AXI4-Stream Frame Serializer
  // =========================================================================
  val stage6a = new ClockingArea(stageCds(6)) {
    val inst = new Stage6aFrameSerializer(cfg)
  }.inst
  stage6a.io.softReset := srStage6
  stage6a.io.iqOvf     := iqOvf
  stage6a.io.trigOvf   := trigOvf
  stage6a.io.candIn << stage5.io.candOut

  io.m_axis_frame_tdata     := stage6a.io.mAxisFrame.payload.fragment
  io.m_axis_frame_tvalid    := stage6a.io.mAxisFrame.valid
  io.m_axis_frame_tlast     := stage6a.io.mAxisFrame.payload.last
  stage6a.io.mAxisFrame.ready := io.m_axis_frame_tready

  // =========================================================================
  // Status & Counter Aggregation
  // =========================================================================
  statusIn.iqOverflowPulse    := io.s_axis_iq_tvalid && !io.s_axis_iq_tready
  statusIn.trigRxPulse        := stage3.io.trigRxPulse
  statusIn.trigServedPulse    := stage3.io.trigServedPulse
  statusIn.trigFifoDropPulse  := stage3.io.trigFifoDropPulse
  statusIn.trigStaleDropPulse := stage3.io.trigStaleDropPulse
  statusIn.ringOverrunPulse   := stage3.io.ringOverrunPulse
  statusIn.frameOutPulse      := stage6a.io.frameOutPulse
  statusIn.frameDropPulse     := stage6a.io.frameDropPulse
  statusIn.sampleCnt          := stage3.io.sampleCnt
  statusIn.noiseFloorU36      := stage2.io.noiseFloorU36
}

/** CLI Verilog-2005 + deterministic .hex ROM emitter (invoked by FuseSoC / CI / tests). */
object AdsbRxCoreGen {
  private def sha256File(path: Path): String = {
    val md    = MessageDigest.getInstance("SHA-256")
    val bytes = Files.readAllBytes(path)
    md.digest(bytes).map("%02x".format(_)).mkString
  }

  private def parseBuildId(raw: String): BigInt = {
    val cleaned = raw.trim.stripPrefix("0x").stripPrefix("0X")
    val parsed  = BigInt(cleaned, 16)
    require(parsed >= 0 && parsed <= BigInt("ffffffff", 16), s"build-id must fit in 32 bits, got: $raw")
    parsed
  }

  private def jsonEscape(s: String): String =
    s.replace("\\", "\\\\").replace("\"", "\\\"")

  def main(args: Array[String]): Unit = {
    var outDir         = "../../rtl/generated"
    var ringDepth      = 16384
    var trigFifoDepth  = 64
    var icaoCacheSets  = 512
    var frameFifoDepth = 32
    var withCsr        = true
    var romDirAttr     = ""
    var buildId        = BigInt("41445342", 16)

    var i = 0
    while (i < args.length) {
      args(i) match {
        case "--out-dir" if i + 1 < args.length =>
          outDir = args(i + 1); i += 2
        case "--ring-depth" if i + 1 < args.length =>
          ringDepth = args(i + 1).toInt; i += 2
        case "--trig-fifo-depth" if i + 1 < args.length =>
          trigFifoDepth = args(i + 1).toInt; i += 2
        case "--icao-cache-sets" if i + 1 < args.length =>
          icaoCacheSets = args(i + 1).toInt; i += 2
        case "--frame-fifo-depth" if i + 1 < args.length =>
          frameFifoDepth = args(i + 1).toInt; i += 2
        case "--build-id" if i + 1 < args.length =>
          buildId = parseBuildId(args(i + 1)); i += 2
        case "--no-csr" =>
          withCsr = false; i += 1
        case "--rom-dir" if i + 1 < args.length =>
          romDirAttr = args(i + 1); i += 2
        case other =>
          throw new IllegalArgumentException(s"Unknown argument: $other")
      }
    }

    val outPath = Paths.get(outDir).toAbsolutePath.normalize()
    Files.createDirectories(outPath)

    // 1. Export deterministic .hex ROM tables
    val hexDigests = RomGenerator.exportAll(outPath)

    // 2. Copy leaf Verilog BlackBox ROM modules alongside AdsbRxCore.v
    val verilogBlackBoxes = Seq("rom_sdp_hex.v", "rom_tdp_hex.v", "cuckoo_rom_bank.v")
    for (vName <- verilogBlackBoxes) {
      val src = Paths.get(VerilogBlackBoxPaths.resolve(vName))
      Files.copy(src, outPath.resolve(vName), StandardCopyOption.REPLACE_EXISTING)
    }

    // 3. Emit AdsbRxCore.v using portable SpinalConfig (zero async resets, globalPrefix="adsb_")
    val romDirForVerilog = if (romDirAttr.nonEmpty) romDirAttr else "."
    val cfg = AdsbRxConfig(
      ringDepth = ringDepth,
      trigFifoDepth = trigFifoDepth,
      icaoCacheSets = icaoCacheSets,
      frameFifoDepth = frameFifoDepth,
      withAxilCsr = withCsr,
      romDir = romDirForVerilog,
      buildId = buildId,
    )
    AdsbSpinalConfig(outPath.toString).generateVerilog(new AdsbRxCore(cfg))

    // 4. Write deterministic manifest.json with parameters and SHA-256 digests
    val verilogFiles = verilogBlackBoxes :+ "AdsbRxCore.v"
    val allDigests: Map[String, String] =
      hexDigests ++ verilogFiles.map(f => f -> sha256File(outPath.resolve(f))).toMap
    val buildIdHex = "%08x".format(buildId.toLong & 0xffffffffL)
    val filesJson = allDigests.toSeq
      .sortBy(_._1)
      .map { case (k, v) => s"""    "${jsonEscape(k)}": "$v"""" }
      .mkString(",\n")
    val manifestJson =
      s"""{
         |  "top": "AdsbRxCore",
         |  "parameters": {
         |    "ring_depth": $ringDepth,
         |    "trig_fifo_depth": $trigFifoDepth,
         |    "icao_cache_sets": $icaoCacheSets,
         |    "frame_fifo_depth": $frameFifoDepth,
         |    "with_csr": $withCsr,
         |    "rom_dir": "${jsonEscape(romDirForVerilog)}",
         |    "build_id": "$buildIdHex"
         |  },
         |  "sha256": {
         |$filesJson
         |  }
         |}
         |""".stripMargin
    Files.write(outPath.resolve("manifest.json"), manifestJson.getBytes(StandardCharsets.UTF_8))

    println(s"Generated AdsbRxCore.v and ROMs in: $outPath")
    for ((k, v) <- allDigests.toSeq.sortBy(_._1)) {
      println(s"  $v  $k")
    }
  }
}
