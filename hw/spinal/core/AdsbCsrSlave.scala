package adsb.core

import spinal.core._

/** Flat standard AXI4-Lite 32-bit slave bundle (8-bit byte address). */
case class AxilCtrlBus() extends Bundle {
  val awaddr  = in UInt (8 bits)
  val awvalid = in Bool ()
  val awready = out Bool ()
  val wdata   = in Bits (32 bits)
  val wstrb   = in Bits (4 bits)
  val wvalid  = in Bool ()
  val wready  = out Bool ()
  val bresp   = out Bits (2 bits)
  val bvalid  = out Bool ()
  val bready  = in Bool ()
  val araddr  = in UInt (8 bits)
  val arvalid = in Bool ()
  val arready = out Bool ()
  val rdata   = out Bits (32 bits)
  val rresp   = out Bits (2 bits)
  val rvalid  = out Bool ()
  val rready  = in Bool ()
}

/** 32-bit AXI4-Lite CSR slave with standalone pure-FPGA reset defaults matching RuntimeCsr().
  *
  * Zero async resets: minimal synchronous reset on CSR/protocol registers; tie s_axil_ctrl
  * valid inputs to 0 for standalone pure-FPGA operation without a host CPU.
  */
class AdsbCsrSlave(val cfg: AdsbRxConfig) extends Component {
  val io = new Bundle {
    val axil     = AxilCtrlBus()
    val csr      = out(AdsbCsrConfig())
    val status   = in(AdsbStatusSignals())
    val iqOvf    = out Bool ()
    val trigOvf  = out Bool ()
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  // =========================================================================
  // Writable Configuration Registers (sync reset to exact RuntimeCsr defaults)
  // =========================================================================
  val enableDcBlocker    = RegInit(True)
  val enableDcNotch      = RegInit(True)
  val enableSpurBlank    = RegInit(True)
  val enable1BitCrc      = RegInit(True)
  val enable2BitCrc      = RegInit(True)
  val enableSoftGate     = RegInit(True)
  val enableIcaoCache    = RegInit(True)
  val requireIcaoHit2Bit = RegInit(False)
  val softResetPulse     = RegInit(False)

  val dcAlphaShift       = RegInit(U(12, 4 bits))
  val dcGateThresh       = RegInit(U(1024, 16 bits))

  val loOffsetBin        = RegInit(S(0, 12 bits))
  val modesHalfBwBins    = RegInit(U(246, 11 bits))
  val dcNotchHalfBins    = RegInit(U(2, 4 bits))

  val detMultQ8          = RegInit(U(3223, 16 bits))
  val preMultQ8          = RegInit(U(1440, 16 bits))

  val spurMultQ8         = RegInit(U(810, 16 bits))
  val spurAlphaShift     = RegInit(U(9, 4 bits))
  val osCfarAlphaShift   = RegInit(U(7, 4 bits))
  val minPersistHops     = RegInit(U(1, 4 bits))

  val softGateCoeff      = RegInit(U(96, 8 bits))
  val dupSuppressSamples = RegInit(U(960, 16 bits))
  val loOffsetQ1_31      = RegInit(S(0, 32 bits))

  // Sticky W1C status flags + monotonic 32-bit stats counters
  val flagIqOvf        = RegInit(False)
  val flagTrigFifoOvf  = RegInit(False)
  val flagTrigStaleOvf = RegInit(False)
  val flagRingOvf      = RegInit(False)
  val flagFrameDropOvf = RegInit(False)

  val cntTrigRx        = RegInit(U(0, 32 bits))
  val cntTrigServed    = RegInit(U(0, 32 bits))
  val cntDropFifo      = RegInit(U(0, 32 bits))
  val cntDropStale     = RegInit(U(0, 32 bits))
  val cntRingOverrun   = RegInit(U(0, 32 bits))
  val cntFramesOut     = RegInit(U(0, 32 bits))
  val cntFrameDrop     = RegInit(U(0, 32 bits))

  val latchBoot = new ClockingArea(bootCd) {
    val sampleCntHiLatch = RegInit(U(0, 16 bits))
    val noiseFloorHiLatch = RegInit(U(0, 4 bits))
  }

  softResetPulse := False

  // Register incoming status pulses by 1 cycle to isolate cross-chip routing from CSR flags/counters
  val evIqOvf        = RegNext(io.status.iqOverflowPulse, init = False)
  val evTrigRx       = RegNext(io.status.trigRxPulse, init = False)
  val evTrigServed   = RegNext(io.status.trigServedPulse, init = False)
  val evTrigFifoDrop = RegNext(io.status.trigFifoDropPulse, init = False)
  val evTrigStale    = RegNext(io.status.trigStaleDropPulse, init = False)
  val evRingOverrun  = RegNext(io.status.ringOverrunPulse, init = False)
  val evFrameOut     = RegNext(io.status.frameOutPulse, init = False)
  val evFrameDrop    = RegNext(io.status.frameDropPulse, init = False)

  when(softResetPulse) {
    flagIqOvf        := False
    flagTrigFifoOvf  := False
    flagTrigStaleOvf := False
    flagRingOvf      := False
    flagFrameDropOvf := False
    cntTrigRx        := 0
    cntTrigServed    := 0
    cntDropFifo      := 0
    cntDropStale     := 0
    cntRingOverrun   := 0
    cntFramesOut     := 0
    cntFrameDrop     := 0
  } otherwise {
    when(evIqOvf) { flagIqOvf := True }
    when(evTrigFifoDrop) { flagTrigFifoOvf := True }
    when(evTrigStale) { flagTrigStaleOvf := True }
    when(evRingOverrun) { flagRingOvf := True }
    when(evFrameDrop) { flagFrameDropOvf := True }

    when(evTrigRx) { cntTrigRx := cntTrigRx + 1 }
    when(evTrigServed) { cntTrigServed := cntTrigServed + 1 }
    when(evTrigFifoDrop) { cntDropFifo := cntDropFifo + 1 }
    when(evTrigStale) { cntDropStale := cntDropStale + 1 }
    when(evRingOverrun) { cntRingOverrun := cntRingOverrun + 1 }
    when(evFrameOut) { cntFramesOut := cntFramesOut + 1 }
    when(evFrameDrop) { cntFrameDrop := cntFrameDrop + 1 }
  }

  // =========================================================================
  // AXI4-Lite Write Channel (1-cycle registered decode for 128+ MHz on ECP5)
  // =========================================================================
  val bvalidReg = RegInit(False)
  val wrPendReg = RegInit(False)
  val wrBoot = new ClockingArea(bootCd) {
    val wrAddr = RegInit(U(0, 6 bits))
    val wrData = RegInit(B(0, 32 bits))
  }
  val wrFire = io.axil.awvalid && io.axil.wvalid && !wrPendReg && (!bvalidReg || io.axil.bready)

  io.axil.awready := wrFire
  io.axil.wready  := wrFire
  io.axil.bvalid  := bvalidReg
  io.axil.bresp   := B"00" // OKAY

  when(bvalidReg && io.axil.bready) {
    bvalidReg := False
  }
  when(wrFire) {
    wrPendReg     := True
    wrBoot.wrAddr := io.axil.awaddr(7 downto 2)
    wrBoot.wrData := io.axil.wdata
  }
  when(wrPendReg) {
    wrPendReg := False
    bvalidReg := True
    val w = wrBoot.wrData
    switch(wrBoot.wrAddr) {
      is(U(0x00 >> 2, 6 bits)) {
        enableDcBlocker    := w(0)
        enableDcNotch      := w(1)
        enableSpurBlank    := w(2)
        enable1BitCrc      := w(3)
        enable2BitCrc      := w(4)
        enableSoftGate     := w(5)
        enableIcaoCache    := w(6)
        requireIcaoHit2Bit := w(7)
        softResetPulse     := w(31)
      }
      is(U(0x04 >> 2, 6 bits)) {
        dcAlphaShift := w(3 downto 0).asUInt
        dcGateThresh := w(31 downto 16).asUInt
      }
      is(U(0x08 >> 2, 6 bits)) {
        loOffsetBin     := w(11 downto 0).asSInt
        modesHalfBwBins := w(22 downto 12).asUInt
        dcNotchHalfBins := w(27 downto 24).asUInt
      }
      is(U(0x0c >> 2, 6 bits)) {
        detMultQ8 := w(15 downto 0).asUInt
        preMultQ8 := w(31 downto 16).asUInt
      }
      is(U(0x10 >> 2, 6 bits)) {
        spurMultQ8       := w(15 downto 0).asUInt
        spurAlphaShift   := w(19 downto 16).asUInt
        osCfarAlphaShift := w(23 downto 20).asUInt
        minPersistHops   := w(27 downto 24).asUInt
      }
      is(U(0x14 >> 2, 6 bits)) {
        softGateCoeff      := w(7 downto 0).asUInt
        dupSuppressSamples := w(31 downto 16).asUInt
      }
      is(U(0x18 >> 2, 6 bits)) {
        loOffsetQ1_31 := w.asSInt
      }
      is(U(0x20 >> 2, 6 bits)) {
        // W1C sticky flags
        when(w(0)) { flagIqOvf := False }
        when(w(1)) { flagTrigFifoOvf := False }
        when(w(2)) { flagTrigStaleOvf := False }
        when(w(3)) { flagRingOvf := False }
        when(w(4)) { flagFrameDropOvf := False }
      }
    }
  }

  // =========================================================================
  // AXI4-Lite Read Channel (3-cycle registered addr -> 3-bit bank MUX -> out)
  // =========================================================================
  val rvalidReg  = RegInit(False)
  val rdPend1Reg = RegInit(False)
  val rdPend2Reg = RegInit(False)
  val rdataBoot = new ClockingArea(bootCd) {
    val rdAddr    = RegInit(U(0, 6 bits))
    val rdBankSel = RegInit(U(0, 2 bits))
    val rdBank0   = RegInit(B(0, 32 bits))
    val rdBank1   = RegInit(B(0, 32 bits))
    val rdBank2   = RegInit(B(0, 32 bits))
    val rdata     = RegInit(B(0, 32 bits))
  }
  val rdFire = io.axil.arvalid && !rdPend1Reg && !rdPend2Reg && (!rvalidReg || io.axil.rready)

  io.axil.arready := rdFire
  io.axil.rvalid  := rvalidReg
  io.axil.rdata   := rdataBoot.rdata
  io.axil.rresp   := B"00" // OKAY

  when(rvalidReg && io.axil.rready) {
    rvalidReg := False
  }

  when(rdPend2Reg) {
    rdPend2Reg      := False
    rvalidReg       := True
    rdataBoot.rdata := rdataBoot.rdBankSel.mux(
      U(0, 2 bits) -> rdataBoot.rdBank0,
      U(1, 2 bits) -> rdataBoot.rdBank1,
      default      -> rdataBoot.rdBank2,
    )
  }

  when(rdFire) {
    rdPend1Reg       := True
    rdataBoot.rdAddr := io.axil.araddr(7 downto 2)
  }

  when(rdPend1Reg) {
    rdPend1Reg := False
    rdPend2Reg := True
    val a6 = rdataBoot.rdAddr
    when(a6 < U(0x24 >> 2, 6 bits)) {
      rdataBoot.rdBankSel := U(0, 2 bits)
    } elsewhen (a6 < U(0x40 >> 2, 6 bits)) {
      rdataBoot.rdBankSel := U(1, 2 bits)
    } otherwise {
      rdataBoot.rdBankSel := U(2, 2 bits)
    }

    // Bank 0 addresses 0x00..0x18 are word indices 0..6 + 0x20 is index 8 -> 3-bit 8:1 MUX + bit-3 select (2 LUTs!)
    val b0Lo = a6(2 downto 0).mux(
      U(0, 3 bits) -> (B(0, 24 bits) ## requireIcaoHit2Bit ## enableIcaoCache ## enableSoftGate ##
        enable2BitCrc ## enable1BitCrc ## enableSpurBlank ## enableDcNotch ## enableDcBlocker),
      U(1, 3 bits) -> (dcGateThresh.asBits ## B(0, 12 bits) ## dcAlphaShift.asBits),
      U(2, 3 bits) -> (B(0, 4 bits) ## dcNotchHalfBins.asBits ## B"0" ## modesHalfBwBins.asBits ## loOffsetBin.asBits),
      U(3, 3 bits) -> (preMultQ8.asBits ## detMultQ8.asBits),
      U(4, 3 bits) -> (B(0, 4 bits) ## minPersistHops.asBits ## osCfarAlphaShift.asBits ## spurAlphaShift.asBits ## spurMultQ8.asBits),
      U(5, 3 bits) -> (dupSuppressSamples.asBits ## B(0, 8 bits) ## softGateCoeff.asBits),
      U(6, 3 bits) -> loOffsetQ1_31.asBits,
      default      -> B(0, 32 bits),
    )
    val b0Flags = B(0, 27 bits) ## flagFrameDropOvf ## flagRingOvf ## flagTrigStaleOvf ## flagTrigFifoOvf ## flagIqOvf
    rdataBoot.rdBank0 := Mux(a6(3), Mux(a6(2 downto 0) === 0, b0Flags, B(0, 32 bits)), b0Lo)

    // Bank 1 addresses 0x24..0x3c are 9..15 (a6(2 downto 0) = 1..7) -> pure 3-bit 8:1 MUX (2 LUTs!)
    val b1 = a6(2 downto 0).mux(
      U(1, 3 bits) -> cntTrigRx.asBits,
      U(2, 3 bits) -> cntTrigServed.asBits,
      U(3, 3 bits) -> cntDropFifo.asBits,
      U(4, 3 bits) -> cntDropStale.asBits,
      U(5, 3 bits) -> cntRingOverrun.asBits,
      U(6, 3 bits) -> cntFramesOut.asBits,
      U(7, 3 bits) -> cntFrameDrop.asBits,
      default      -> B(0, 32 bits),
    )
    rdataBoot.rdBank1 := b1

    val b2 = B(0, 32 bits)
    switch(a6) {
      is(U(0x40 >> 2, 6 bits)) {
        b2                         := io.status.sampleCnt(31 downto 0).asBits
        latchBoot.sampleCntHiLatch := io.status.sampleCnt(47 downto 32)
      }
      is(U(0x44 >> 2, 6 bits)) { b2 := B(0, 16 bits) ## latchBoot.sampleCntHiLatch.asBits }
      is(U(0x48 >> 2, 6 bits)) {
        b2                          := io.status.noiseFloorU36(31 downto 0).asBits
        latchBoot.noiseFloorHiLatch := io.status.noiseFloorU36(35 downto 32)
      }
      is(U(0x4c >> 2, 6 bits)) { b2 := B(0, 28 bits) ## latchBoot.noiseFloorHiLatch.asBits }
      is(U(0x78 >> 2, 6 bits)) { b2 := U(cfg.ringDepth, 16 bits).asBits ## U(cfg.trigFifoDepth, 8 bits).asBits ## U(16, 8 bits).asBits }
      is(U(0x7c >> 2, 6 bits)) { b2 := B(cfg.buildId, 32 bits) }
    }
    rdataBoot.rdBank2 := b2
  }

  // Drive CSR output bundle
  io.csr.enableDcBlocker    := enableDcBlocker
  io.csr.dcAlphaShift       := dcAlphaShift
  io.csr.dcGateThresh       := dcGateThresh
  io.csr.enableDcNotch      := enableDcNotch
  io.csr.enableSpurBlank    := enableSpurBlank
  io.csr.loOffsetBin        := loOffsetBin
  io.csr.modesHalfBwBins    := modesHalfBwBins
  io.csr.dcNotchHalfBins    := dcNotchHalfBins
  io.csr.detMultQ8          := detMultQ8
  io.csr.preMultQ8          := preMultQ8
  io.csr.spurMultQ8         := spurMultQ8
  io.csr.spurAlphaShift     := spurAlphaShift
  io.csr.osCfarAlphaShift   := osCfarAlphaShift
  io.csr.minPersistHops     := minPersistHops
  io.csr.enable1BitCrc      := enable1BitCrc
  io.csr.enable2BitCrc      := enable2BitCrc
  io.csr.enableSoftGate     := enableSoftGate
  io.csr.enableIcaoCache    := enableIcaoCache
  io.csr.requireIcaoHit2Bit := requireIcaoHit2Bit
  io.csr.softGateCoeff      := softGateCoeff
  io.csr.dupSuppressSamples := dupSuppressSamples
  io.csr.loOffsetQ1_31      := loOffsetQ1_31
  io.csr.softReset          := softResetPulse

  io.iqOvf   := flagIqOvf
  io.trigOvf := flagTrigFifoOvf || flagTrigStaleOvf || flagRingOvf
}
