package boom.fdip.ifu.bpd.tage

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}

/** sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TagePackedSRAMCheck' */
object TagePackedSRAMCheck {
  private val baseParameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8,
      globalHistoryLength = 119))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("tage-sram-test")))))
    val manager = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(TLSlaveParameters.v1(
      address = Seq(AddressSet(0, BigInt("ffffffff", 16))),
      supportsGet = TransferSizes(1, 8))), beatBytes = 8)))
    manager := visibility := client
    lazy val module = new LazyModuleImp(this) {}
  }
  private val widths = LazyModule(new AddressWidths()(baseParameters))
  private implicit val p: Parameters = baseParameters.alterPartial {
    case TileVisibilityNodeKey => widths.visibility
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = simulate(new TageTable(64, 10, 4, 512)) { d =>
    def resetTable(): Unit = {
      zeroInputs(d.io)
      d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
      d.clock.step(64)
    }
    def read(row: Int): Unit = {
      for (w <- 0 until 2) {
        d.io.readReq(w).valid.poke(true)
        d.io.readReq(w).bits.setIdx.poke(row)
      }
      d.clock.step()
    }
    def write(row: Int, mask: Int = 3, useful: Boolean = true): Unit = {
      d.io.writeReq.valid.poke(true)
      val req = d.io.writeReq.bits
      req.setIdx.poke(row)
      for (w <- 0 until 2) {
        req.wayMask(w).poke((mask & (1 << w)) != 0)
        req.writeEntry(w).poke(true)
        req.writeUseful(w).poke(useful)
        req.entry(w).valid.poke(true)
        req.entry(w).tag.poke(row + w * 64)
        req.entry(w).ctr.poke((row + w) % 8)
        req.u(w).poke((row + w) % 4)
      }
    }

    resetTable()
    for (row <- 0 until 64) {
      read(row)
      for (w <- 0 until 2) {
        d.io.readResp(w).valid.expect(false.B)
        d.io.readResp(w).u.expect(0)
      }
    }
    for (w <- 0 until 2) d.io.readReq(w).valid.poke(false)
    for (row <- 0 until 64) {
      write(row); d.clock.step()
    }
    d.io.writeReq.valid.poke(false)
    for (row <- 0 until 64) {
      read(row)
      for (w <- 0 until 2) {
        d.io.readResp(w).valid.expect(true.B)
        d.io.readResp(w).tag.expect(row + w * 64)
        d.io.readResp(w).ctr.expect((row + w) % 8)
        d.io.readResp(w).u.expect((row + w) % 4)
      }
    }

    for (w <- 0 until 2) d.io.readReq(w).valid.poke(false)
    var waited = 0
    while (!d.io.clearUseful.valid.peek().litToBoolean && waited < 600) {
      d.clock.step(); waited += 1
    }
    assert(waited < 600, "useful aging did not start")

    // During aging, useful writes use the clear index while the main entry
    // writes a different row.  A useful update in the same request is rejected.
    write(63, mask = 1)
    d.io.writeReq.bits.entry(0).tag.poke(777)
    d.io.writeReq.bits.entry(0).ctr.poke(6)
    d.io.writeReq.bits.u(0).poke(3)
    d.io.writeEntryAccepted(0).expect(true.B)
    d.io.writeUsefulAccepted(0).expect(false.B)
    read(63)
    d.io.writeReq.valid.poke(false)
    for (w <- 0 until 2) d.io.readReq(w).valid.poke(false)
    while (d.io.clearUseful.valid.peek().litToBoolean) d.clock.step()

    for (row <- 0 until 64) {
      read(row)
      for (w <- 0 until 2) {
        d.io.readResp(w).valid.expect(true.B)
        d.io.readResp(w).tag.expect(if (row == 63 && w == 0) 777 else row + w * 64)
        d.io.readResp(w).ctr.expect(if (row == 63 && w == 0) 6 else (row + w) % 8)
        d.io.readResp(w).u.expect(0)
      }
    }

    // Reset must clear every folded slot, not merely one slot per physical word.
    resetTable()
    for (row <- 0 until 64) {
      read(row)
      for (w <- 0 until 2) {
        d.io.readResp(w).valid.expect(false.B)
        d.io.readResp(w).u.expect(0)
      }
    }
    println("PASS: TAGE packed entry/useful storage, all slots and ways, reset, aging and simultaneous main write")
  }
}
