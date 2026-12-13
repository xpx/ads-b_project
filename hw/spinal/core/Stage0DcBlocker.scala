package adsb.core

import adsb.dsp.{ComplexSInt, FixedPointOps}
import spinal.core._
import spinal.lib._

/** Stage 0: Bit-accurate Gated Digital DC Blocker matching sim/golden_model/stage0_dc_blocker.py.
  *
  * Zero async resets:
  * - Output data payload lives in BOOT domain (initial value 0, zero reset routing).
  * - Only `outValid` and `dcAccI/Q` use minimal synchronous reset (+ softReset).
  */
class Stage0DcBlocker extends Component {
  val io = new Bundle {
    val inIq  = slave Stream (ComplexSInt(16))
    val outIq = master Stream (ComplexSInt(16))
    val csr   = in(AdsbCsrConfig())
  }

  val outValid = RegInit(False)
  val dcAccI   = RegInit(S(0, 32 bits))
  val dcAccQ   = RegInit(S(0, 32 bits))

  val bootCd = AdsbSpinalConfig.bootCd(clockDomain)
  val bootArea = new ClockingArea(bootCd) {
    val outData = Reg(ComplexSInt(16))
    outData.re init S(0, 16 bits)
    outData.im init S(0, 16 bits)
  }

  io.inIq.ready  := !outValid || io.outIq.ready
  io.outIq.valid := outValid
  io.outIq.payload := bootArea.outData

  // Clamp runtime dcAlphaShift <= 12 so accShift = dcAlphaShift + 4 <= 16 (fits signed 32-bit)
  val alphaShift = Mux(io.csr.dcAlphaShift > U(12, 4 bits), U(12, 4 bits), io.csr.dcAlphaShift)
  val accShift   = (alphaShift.resize(5 bits) + U(4, 5 bits)) // 4..16

  def roundAccToQ15(acc: SInt): SInt = {
    val accExt = acc.resize(33 bits)
    val half   = (S(1, 33 bits) |<< (accShift - 1))
    val mask   = ((U(1, 32 bits) |<< accShift) - U(1, 32 bits))
    val biased = accExt + half
    val y      = (biased >> accShift).resize(18 bits)
    val isTie  = (biased.asUInt(31 downto 0) & mask) === U(0, 32 bits)
    Mux(isTie, (y(17 downto 1) ## False).asSInt, y)
  }

  val dcI = roundAccToQ15(dcAccI)
  val dcQ = roundAccToQ15(dcAccQ)

  val xi = io.inIq.payload.re
  val xq = io.inIq.payload.im

  val subI = FixedPointOps.satSigned(xi.resize(18 bits) - dcI, 16)
  val subQ = FixedPointOps.satSigned(xq.resize(18 bits) - dcQ, 16)
  val bypI = FixedPointOps.satSigned(xi, 16)
  val bypQ = FixedPointOps.satSigned(xq, 16)

  // Quiet-sample gate: |I| + |Q| < dc_gate_thresh
  val absI = xi.abs // UInt(16 bits)
  val absQ = xq.abs // UInt(16 bits)
  val mag  = absI.resize(17 bits) + absQ.resize(17 bits)

  // Accumulator symmetric saturation bound: (1 << (15 + accShift)) - 1
  val accMaxU = (U(1, 33 bits) |<< (accShift + U(15, 5 bits))) - U(1, 33 bits)
  val accMax  = accMaxU.asSInt
  val accMin  = -accMax

  def satAcc(v: SInt): SInt = {
    val res = SInt(32 bits)
    when(v > accMax) {
      res := accMax(31 downto 0)
    } elsewhen (v < accMin) {
      res := accMin(31 downto 0)
    } otherwise {
      res := v(31 downto 0)
    }
    res
  }

  when(io.csr.softReset) {
    outValid := False
    dcAccI   := S(0, 32 bits)
    dcAccQ   := S(0, 32 bits)
  } otherwise {
    when(io.inIq.ready) {
      outValid := io.inIq.valid
      when(io.inIq.valid) {
        bootArea.outData.re := Mux(io.csr.enableDcBlocker, subI, bypI)
        bootArea.outData.im := Mux(io.csr.enableDcBlocker, subQ, bypQ)

        when(io.csr.enableDcBlocker && (mag < io.csr.dcGateThresh.resize(17 bits))) {
          val errI  = (xi.resize(33 bits) |<< accShift) - dcAccI.resize(33 bits)
          val errQ  = (xq.resize(33 bits) |<< accShift) - dcAccQ.resize(33 bits)
          val nextI = dcAccI.resize(33 bits) + (errI >> alphaShift)
          val nextQ = dcAccQ.resize(33 bits) + (errQ >> alphaShift)
          dcAccI := satAcc(nextI)
          dcAccQ := satAcc(nextQ)
        }
      }
    }
  }
}
