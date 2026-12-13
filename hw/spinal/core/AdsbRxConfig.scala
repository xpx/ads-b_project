package adsb.core

import adsb.dsp.FixedPointOps
import spinal.core._

/** Compile-time hardware parameters mirroring sim/golden_model/config.py CoreParams. */
case class AdsbRxConfig(
    ringDepth: Int = 16384,        // 16k full spec; 8,192 for BRAM-Opt A/B
    ringStaleMargin: Int = 256,
    trigFifoDepth: Int = 64,
    combineMagShift: Int = 2,      // Q5.16 -> Q4.14 (18-bit signed) before Mag^2
    icaoCacheSets: Int = 512,      // 512 sets x 2 ways = 1,024 entries (0.5 BRAM36 / 1 EBR18)
    frameFifoDepth: Int = 32,      // 32 frames x 8 beats = 256 x 32-bit words
    withAxilCsr: Boolean = true,
    romDir: String = ".",
    buildId: BigInt = BigInt("41445342", 16), // "ADSB"
) {
  require(isPow2(ringDepth) && ringDepth >= 4096, s"ringDepth must be pow2 >= 4096, got $ringDepth")
  require(isPow2(trigFifoDepth) && trigFifoDepth >= 16, s"trigFifoDepth must be pow2 >= 16")
  require(isPow2(icaoCacheSets) && icaoCacheSets >= 16, s"icaoCacheSets must be pow2 >= 16")
  require(isPow2(frameFifoDepth) && frameFifoDepth >= 8, s"frameFifoDepth must be pow2 >= 8")

  val fftN: Int           = 128
  val fftTaps: Int        = 7
  val fftSubbin: Int      = 2
  val fftZpBins: Int      = fftN * fftTaps * fftSubbin // 1,792
  val payloadSamples: Int = fftN * fftTaps             // 896
  val stage4Samples: Int  = 1160

  // Exact C_avg/N0 calibration offset in signed Q8.8 dB-Hz:
  // K_cal = 10 * log10((7 * 8e6) / (16 * 2^(2*s) * 896^2))
  val cn0CalQ8_8: Int = {
    val kCalDb = 10.0 * Math.log10((7.0 * 8000000.0) / (16.0 * (1 << (2 * combineMagShift)) * (896.0 * 896.0)))
    Math.rint(kCalDb * 256.0).toInt
  }

  def romPath(filename: String): String =
    if (romDir.isEmpty || romDir == ".") filename else s"$romDir/$filename"
}

/** Runtime-configurable CSR bundle mirroring sim/golden_model/config.py RuntimeCsr. */
case class AdsbCsrConfig() extends Bundle {
  // Stage 0
  val enableDcBlocker = Bool()
  val dcAlphaShift    = UInt(4 bits)  // default 12 (clamped <= 12)
  val dcGateThresh    = UInt(16 bits) // default 1024

  // Stage 2
  val enableDcNotch    = Bool()
  val enableSpurBlank  = Bool()
  val loOffsetBin      = SInt(12 bits) // default 0 (signed sub-bins = round(lo_offset_hz / 4464.2857))
  val modesHalfBwBins  = UInt(11 bits) // default 246 (~1.1 MHz)
  val dcNotchHalfBins  = UInt(4 bits)  // default 2
  val detMultQ8        = UInt(16 bits) // default 3223 (11.0 dB)
  val preMultQ8        = UInt(16 bits) // default 1440 (7.5 dB)
  val spurMultQ8       = UInt(16 bits) // default 810  (5.0 dB)
  val spurAlphaShift   = UInt(4 bits)  // default 9
  val osCfarAlphaShift = UInt(4 bits)  // default 7
  val minPersistHops   = UInt(4 bits)  // default 1

  // Stage 5
  val enable1BitCrc       = Bool()
  val enable2BitCrc       = Bool()
  val enableSoftGate      = Bool()
  val enableIcaoCache     = Bool()
  val requireIcaoHit2Bit  = Bool()
  val softGateCoeff       = UInt(8 bits)  // default 96
  val dupSuppressSamples  = UInt(16 bits) // default 960
  val loOffsetQ1_31       = SInt(32 bits) // default 0

  // Control pulse
  val softReset = Bool()

  /** Assign standalone pure-FPGA reset defaults matching RuntimeCsr(). */
  def assignDefaults(): Unit = {
    enableDcBlocker    := True
    dcAlphaShift       := U(12, 4 bits)
    dcGateThresh       := U(1024, 16 bits)
    enableDcNotch      := True
    enableSpurBlank    := True
    loOffsetBin        := S(0, 12 bits)
    modesHalfBwBins    := U(246, 11 bits)
    dcNotchHalfBins    := U(2, 4 bits)
    detMultQ8          := U(3223, 16 bits)
    preMultQ8          := U(1440, 16 bits)
    spurMultQ8         := U(810, 16 bits)
    spurAlphaShift     := U(9, 4 bits)
    osCfarAlphaShift   := U(7, 4 bits)
    minPersistHops     := U(1, 4 bits)
    enable1BitCrc      := True
    enable2BitCrc      := True
    enableSoftGate     := True
    enableIcaoCache    := True
    requireIcaoHit2Bit := False
    softGateCoeff      := U(96, 8 bits)
    dupSuppressSamples := U(960, 16 bits)
    loOffsetQ1_31      := S(0, 32 bits)
    softReset          := False
  }
}

/** Status strobes & live monitors routed from pipeline stages to CSR slave. */
case class AdsbStatusSignals() extends Bundle {
  val iqOverflowPulse     = Bool()
  val trigRxPulse         = Bool()
  val trigServedPulse     = Bool()
  val trigFifoDropPulse   = Bool()
  val trigStaleDropPulse  = Bool()
  val ringOverrunPulse    = Bool()
  val frameOutPulse       = Bool()
  val frameDropPulse      = Bool()
  val sampleCnt           = UInt(48 bits)
  val noiseFloorU36       = UInt(36 bits)
}

/** Standard SpinalConfig enforcing zero async resets, globalPrefix, and deterministic Verilog-2005. */
object AdsbSpinalConfig {
  def apply(targetDir: String = "rtl/generated"): SpinalConfig =
    SpinalConfig(
      mode = Verilog,
      targetDirectory = targetDir,
      globalPrefix = "adsb_",
      inlineRom = false,
      oneFilePerComponent = false,
      headerWithDate = false,
      anonymSignalPrefix = "tmp",
      defaultClockDomainFrequency = FixedFrequency(128 MHz),
      defaultConfigForClockDomains = ClockDomainConfig(
        clockEdge = RISING,
        resetKind = SYNC,
        resetActiveLevel = LOW,
      ),
    )

  def bootCd(cd: ClockDomain): ClockDomain = FixedPointOps.bootClockDomain(cd)
}
