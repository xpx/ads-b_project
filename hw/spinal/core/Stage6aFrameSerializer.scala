package adsb.core

import adsb.dsp.SdpBram
import spinal.core._
import spinal.lib._

/** Stage 6a: Portable 256-bit (8-beat x 32-bit) AXI4-Stream Frame Serializer.
  *
  * Exact wire format matching doc/tool_flow.md §5.1 & sim/golden_model/stage6a_framing.py:
  * - Beat 0: payload[111:80]
  * - Beat 1: payload[79:48]
  * - Beat 2: payload[47:16]
  * - Beat 3: {payload[15:0], flags[15:0]}
  * - Beat 4: toa_samples_uq48_16[63:32]
  * - Beat 5: toa_samples_uq48_16[31:0]
  * - Beat 6: freq_norm_q1_31[31:0]
  * - Beat 7: {cn0_dbhz_q8_8[15:0], seq_num[15:0]} (tlast = 1)
  *
  * Backed by a 32-frame (256 x 33-bit) SDP BRAM FIFO (0.5 BRAM36 / 1 EBR18).
  * Zero async resets; non-blocking ingress (drops entire frame on full & pulses frameDropPulse).
  */
class Stage6aFrameSerializer(val cfg: AdsbRxConfig) extends Component {
  val fifoWords = cfg.frameFifoDepth * 8 // 256 words for 32 frames
  val ptrW      = log2Up(fifoWords)      // 8 bits

  val io = new Bundle {
    val softReset      = in Bool ()
    val iqOvf          = in Bool ()
    val trigOvf        = in Bool ()
    val candIn         = slave Flow (Stage5Candidate())
    val mAxisFrame     = master Stream (Fragment(Bits(32 bits)))
    val frameOutPulse  = out Bool ()
    val frameDropPulse = out Bool ()
  }

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)

  val fifoMem = new SdpBram(Bits(33 bits), fifoWords) // [32]=tlast, [31:0]=tdata

  // Minimal sync FIFO pointers & control
  val wrPtr      = RegInit(U(0, ptrW + 1 bits))
  val rdPtr      = RegInit(U(0, ptrW + 1 bits))
  val seqNum     = RegInit(U(0, 16 bits))
  val pushActive = RegInit(False)
  val pushBeat   = RegInit(U(0, 3 bits))
  val dropPulse  = RegInit(False)
  val outPulse   = RegInit(False)

  dropPulse := False
  outPulse  := False

  val pushBoot = new ClockingArea(bootCd) {
    val beats = Vec(RegInit(B(0, 32 bits)), 8)
  }

  val fifoCount  = (wrPtr - rdPtr).resize(ptrW + 1 bits)
  val freeWords  = U(fifoWords, ptrW + 1 bits) - fifoCount
  // Pre-register room check (fifoWords >= 64, Stage 5 frames arrive thousands of cycles apart -> 0 hazard)
  val hasRoomReg = RegNext(freeWords >= U(8, ptrW + 1 bits), init = True)

  // Pack incoming candidate into exact 8-beat layout
  val c       = io.candIn.payload
  val flags16 = B(0, 5 bits) ## io.trigOvf ## io.iqOvf ## c.shiftAmbig ## c.icaoHit ## c.df.asBits ## c.errBits.asBits

  when(io.softReset) {
    wrPtr      := 0
    seqNum     := 0
    pushActive := False
    pushBeat   := 0
  } otherwise {
    when(io.candIn.valid) {
      when(!pushActive && hasRoomReg) {
        pushBoot.beats(0) := c.payload112(111 downto 80)
        pushBoot.beats(1) := c.payload112(79 downto 48)
        pushBoot.beats(2) := c.payload112(47 downto 16)
        pushBoot.beats(3) := c.payload112(15 downto 0) ## flags16
        pushBoot.beats(4) := c.toaUq48_16(63 downto 32).asBits
        pushBoot.beats(5) := c.toaUq48_16(31 downto 0).asBits
        pushBoot.beats(6) := c.freqNormQ1_31.asBits
        pushBoot.beats(7) := c.cn0DbHzQ8_8.asBits ## seqNum.asBits
        seqNum            := seqNum + 1
        pushActive        := True
        pushBeat          := 0
        outPulse          := True
      } otherwise {
        dropPulse := True
      }
    }

    when(pushActive) {
      wrPtr := wrPtr + 1
      when(pushBeat === U(7, 3 bits)) {
        pushActive := False
        pushBeat   := 0
      } otherwise {
        pushBeat := pushBeat + 1
      }
    }
  }

  // Direct registered write port -> DP16KD.DIA/DIB (cuts 8.12 ns fifoMem.DIB11 to ~3 ns!)
  val fifoWrEnR   = RegNext(pushActive && !io.softReset, init = False)
  val wrPtrCommit = RegInit(U(0, ptrW + 1 bits))
  when(io.softReset) {
    wrPtrCommit := 0
  } otherwise {
    wrPtrCommit := wrPtr
  }
  val fifoWrBoot = new ClockingArea(bootCd) {
    val wrAddr = RegNext(wrPtr(ptrW - 1 downto 0), init = U(0, ptrW bits))
    val wrData = RegNext((pushBeat === U(7, 3 bits)) ## pushBoot.beats(pushBeat), init = B(0, 33 bits))
  }

  fifoMem.io.wrEn   := fifoWrEnR
  fifoMem.io.wrAddr := fifoWrBoot.wrAddr
  fifoMem.io.wrData := fifoWrBoot.wrData

  // =========================================================================
  // Read Side: 2-cycle SdpBram -> 4-entry FWFT skid FIFO for full-rate AXI4-Stream
  // =========================================================================
  val skidDepth = 4
  val skidWrPtr = RegInit(U(0, 3 bits))
  val skidRdPtr = RegInit(U(0, 3 bits))
  val rdPipe1   = RegInit(False)
  val rdPipe2   = RegInit(False)

  val skidMem = new ClockingArea(bootCd) {
    val entries = Vec(RegInit(B(0, 33 bits)), skidDepth)
  }

  val skidCount   = (skidWrPtr - skidRdPtr).resize(3 bits)
  val inFlight    = rdPipe1.asUInt.resize(3 bits) + rdPipe2.asUInt.resize(3 bits)
  val fifoEmpty   = wrPtrCommit === rdPtr
  val canIssueRd  = !fifoEmpty && ((skidCount + inFlight) < U(skidDepth, 3 bits)) && !io.softReset

  fifoMem.io.rdEn   := canIssueRd
  fifoMem.io.rdAddr := rdPtr(ptrW - 1 downto 0)

  val skidEmpty = skidWrPtr === skidRdPtr
  io.mAxisFrame.valid            := !skidEmpty
  io.mAxisFrame.payload.fragment := skidMem.entries(skidRdPtr(1 downto 0))(31 downto 0)
  io.mAxisFrame.payload.last     := skidMem.entries(skidRdPtr(1 downto 0))(32)

  when(io.softReset) {
    rdPtr     := 0
    skidWrPtr := 0
    skidRdPtr := 0
    rdPipe1   := False
    rdPipe2   := False
  } otherwise {
    rdPipe1 := canIssueRd
    rdPipe2 := rdPipe1
    when(canIssueRd) {
      rdPtr := rdPtr + 1
    }
    when(rdPipe2) {
      skidMem.entries(skidWrPtr(1 downto 0)) := fifoMem.io.rdData
      skidWrPtr := skidWrPtr + 1
    }
    when(io.mAxisFrame.fire) {
      skidRdPtr := skidRdPtr + 1
    }
  }

  io.frameOutPulse  := outPulse
  io.frameDropPulse := dropPulse
}
