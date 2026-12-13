package adsb.core

import adsb.dsp.{ComplexSInt, RomGenerator, VerilogBlackBoxPaths}
import java.nio.file.{Files, Paths, StandardCopyOption}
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

  // =========================================================================
  // Stage 0: Gated Digital DC Blocker
  // =========================================================================
  val stage0 = new Stage0DcBlocker
  stage0.io.csr              := csrCfg
  stage0.io.inIq.valid       := io.s_axis_iq_tvalid
  stage0.io.inIq.payload.re  := io.s_axis_iq_tdata(15 downto 0).asSInt
  stage0.io.inIq.payload.im  := io.s_axis_iq_tdata(31 downto 16).asSInt
  io.s_axis_iq_tready        := stage0.io.inIq.ready

  // =========================================================================
  // Stage 1: Continuous 896-pt Overlapped FFT (2x Sub-Bin, 1,792 Bins)
  // =========================================================================
  val stage1 = new Stage1OverlappedFft(cfg)
  stage1.io.softReset := csrCfg.softReset
  stage1.io.inIq << stage0.io.outIq

  // =========================================================================
  // Stage 2: Masked 1D Peak Detector, CW Spur Blanker, OS-CFAR & Parabolic Freq
  // =========================================================================
  val stage2 = new Stage2PeakDetector(cfg)
  stage2.io.csr        := csrCfg
  stage2.io.inValid    := stage1.io.outValid
  stage2.io.inBinK     := stage1.io.outBinK
  stage2.io.inWinStart := stage1.io.outWinStart
  stage2.io.inMagRe    := stage1.io.outMagRe
  stage2.io.inMagIm    := stage1.io.outMagIm

  // =========================================================================
  // Stage 3: Elastic 64-bit Packed IQ Ring Buffer & Safe 64x72 Trigger FIFO
  // =========================================================================
  val stage3 = new Stage3RingBuffer(cfg)
  stage3.io.softReset := csrCfg.softReset
  // Tap post-Stage-0 IQ stream on every accepted sample
  stage3.io.iqValid   := stage0.io.outIq.fire
  stage3.io.iqData    := stage0.io.outIq.payload
  stage3.io.trigIn << stage2.io.trigOut

  // =========================================================================
  // Stage 4: 2-Pass Coherent Mixer, Centered CORDIC Phase Sync & Manchester MF
  // =========================================================================
  val stage4 = new Stage4Demod(cfg)
  stage4.io.softReset := csrCfg.softReset
  stage4.io.abort     := stage3.io.stage4Abort
  stage4.io.start     := stage3.io.stage4Start
  stage4.io.dispatch  := stage3.io.stage4Dispatch
  stage3.io.rdEn         := stage4.io.rdEn
  stage3.io.rdSampleAddr := stage4.io.rdSampleAddr
  stage4.io.rdIq         := stage3.io.rdIq

  // =========================================================================
  // Stage 5: Overlapped Sliding CRC-24, 2-Slot Cuckoo ROM, ICAO & TOA
  // =========================================================================
  val stage5 = new Stage5Decoder(cfg)
  stage5.io.csr         := csrCfg
  stage5.io.jobStart    := stage4.io.jobStart
  stage5.io.jobAbort    := stage4.io.jobAbort
  stage5.io.jobDispatch := stage4.io.jobDispatch
  stage5.io.mfValid     := stage4.io.mfValid
  stage5.io.mfIdx       := stage4.io.mfIdx
  stage5.io.mfM         := stage4.io.mfM
  stage5.io.mfLlr       := stage4.io.mfLlr
  stage5.io.mfSdc       := stage4.io.mfSdc
  stage5.io.pass2Done   := stage4.io.pass2Done

  // Hold Stage 3 dispatch until BOTH Stage 4 and Stage 5 are idle (protects m_mem)
  stage3.io.stage4Busy := stage4.io.busy || stage5.io.busy

  // =========================================================================
  // Stage 6a: Portable 256-bit (8-beat x 32-bit) AXI4-Stream Frame Serializer
  // =========================================================================
  val stage6a = new Stage6aFrameSerializer(cfg)
  stage6a.io.softReset := csrCfg.softReset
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
  def main(args: Array[String]): Unit = {
    var outDir     = "../../rtl/generated"
    var ringDepth  = 16384
    var withCsr    = true
    var romDirAttr = ""

    var i = 0
    while (i < args.length) {
      args(i) match {
        case "--out-dir" if i + 1 < args.length =>
          outDir = args(i + 1); i += 2
        case "--ring-depth" if i + 1 < args.length =>
          ringDepth = args(i + 1).toInt; i += 2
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
    val digests = RomGenerator.exportAll(outPath)

    // 2. Copy leaf Verilog BlackBox ROM modules alongside AdsbRxCore.v
    for (vName <- Seq("rom_sdp_hex.v", "rom_tdp_hex.v", "cuckoo_rom_bank.v")) {
      val src = Paths.get(VerilogBlackBoxPaths.resolve(vName))
      Files.copy(src, outPath.resolve(vName), StandardCopyOption.REPLACE_EXISTING)
    }

    // 3. Emit AdsbRxCore.v using portable SpinalConfig (zero async resets, globalPrefix="adsb_")
    val romDirForVerilog = if (romDirAttr.nonEmpty) romDirAttr else "."
    val cfg = AdsbRxConfig(
      ringDepth = ringDepth,
      withAxilCsr = withCsr,
      romDir = romDirForVerilog,
    )
    AdsbSpinalConfig(outPath.toString).generateVerilog(new AdsbRxCore(cfg))

    println(s"Generated AdsbRxCore.v and ROMs in: $outPath")
    for ((k, v) <- digests.toSeq.sortBy(_._1)) {
      println(s"  $v  $k")
    }
  }
}
