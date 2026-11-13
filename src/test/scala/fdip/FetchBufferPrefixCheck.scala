package boom.fdip.ifu

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util.Cat
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}

/** sbt 'boom/Test/runMain boom.fdip.ifu.FetchBufferPrefixCheck' */
object FetchBufferPrefixCheck {
  private val base: Parameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8, decodeWidth = 4))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("fb-test")))))
    val manager = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(TLSlaveParameters.v1(
      address = Seq(AddressSet(0, BigInt("ffffffff", 16))),
      supportsGet = TransferSizes(1, 8))), beatBytes = 8)))
    manager := visibility := client
    lazy val module = new LazyModuleImp(this) {}
  }
  private val widths = LazyModule(new AddressWidths()(base))
  private implicit val p: Parameters = base.alterPartial {
    case TileVisibilityNodeKey => widths.visibility
  }

  private class Probe extends FetchBuffer {
    val observedTail = IO(Output(UInt(numEntries.W)))
    observedTail := tail
    var reference = tail
    for (i <- 0 until fetchWidth) {
      assert(enq_idxs(i) === reference, s"prefix enqueue address lane $i")
      reference = Mux(in_mask(i), Cat(reference(numEntries - 2, 0), reference(numEntries - 1)), reference)
    }
    assert(enq_idx === reference, "prefix next tail")
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = simulate(new Probe) { d =>
    zeroInputs(d.io)
    d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
    val tails = scala.collection.mutable.Set.empty[BigInt]
    // Advance one slot at a time to exercise every circular tail position.
    for (_ <- 0 until 64) {
      d.io.enq.valid.poke(true); d.io.enq.bits.mask.poke(1)
      d.io.deq.ready.poke(true)
      tails += d.observedTail.peek().litValue
      d.clock.step()
    }
    assert(tails.size == 16, s"missed circular tail positions: ${tails.size}")
    for (pass <- 0 until 4; mask <- 0 until 256) {
      d.io.enq.valid.poke(true)
      d.io.enq.bits.mask.poke(mask)
      d.io.deq.ready.poke((mask + pass) % 7 >= 2)
      d.io.clear.poke((mask + pass) % 61 == 60)
      d.clock.step()
    }
    d.io.clear.poke(false); d.io.enq.valid.poke(false)
    d.io.deq.ready.poke(true); d.clock.step(20)
    println("PASS: FetchBuffer prefix addresses and next tail match serial reference; all 256 masks, all 16 tails, stalls and clear")
  }
}
