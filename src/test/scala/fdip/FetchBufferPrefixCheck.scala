package boom.fdip.ifu

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util.{Cat, PopCount}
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
      // Removed lanes may have different candidate slots; they never write.
      when(in_mask(i)) {
        assert(enq_idxs(i) === reference, s"prefix enqueue address lane $i")
      }
      reference = Mux(in_mask(i), Cat(reference(numEntries - 2, 0), reference(numEntries - 1)), reference)
    }
    assert(enq_idx === reference, "prefix next tail")
    for (j <- 0 until numEntries) {
      assert(PopCount((0 until fetchWidth).map(i => in_mask(i) && enq_idxs(i)(j))) <= 1.U,
        s"multiple input lanes write slot $j")
    }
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
    case class Expected(inst: BigInt, isRvc: Boolean, edge: Boolean, taken: Boolean,
      ftq: Int, pf: Boolean, ae: Boolean)
    val queue = scala.collection.mutable.Queue.empty[Expected]
    val tails = scala.collection.mutable.Set.empty[BigInt]
    var cycle = 0
    var tailIndex = 0
    var accepted = 0
    var truncated = 0
    var stalls = 0
    var simultaneous = 0
    var cleared = 0
    var invalid = 0

    def step(raw: Int, mask: Int, valid: Boolean, ready: Boolean, clear: Boolean = false): Unit = {
      require((mask & ~raw) == 0)
      // Every test packet obeys PreChecker's suffix-removal contract.
      require((-1 until 8).exists(cut => mask == (raw & ((1 << (cut + 1)) - 1))))
      val edge = cycle % 7 == 0
      val cfiValid = cycle % 3 != 0
      val cfi = cycle % 8
      val ftq = cycle % 16
      val pf = cycle % 11 == 0
      val ae = cycle % 13 == 0
      val incoming = (0 until 8).map { i =>
        val rvc = (cycle + i) % 2 == 0
        Expected(BigInt(0x10000003L + cycle * 32L + i * 4L), rvc,
          edge && i == 0, cfiValid && cfi == (if (rvc || (edge && i == 0)) i else i + 1),
          ftq, pf, ae)
      }
      d.io.enq.valid.poke(valid)
      d.io.enq.bits.raw_mask.poke(raw)
      d.io.enq.bits.mask.poke(mask)
      d.io.enq.bits.pc.poke(0x80000000L + cycle * 16L)
      d.io.enq.bits.edge_inst.poke(edge)
      d.io.enq.bits.ftq_idx.poke(ftq)
      d.io.enq.bits.cfiPosition.valid.poke(cfiValid)
      d.io.enq.bits.cfiPosition.bits.poke(cfi)
      d.io.enq.bits.xcpt_pf_if.poke(pf)
      d.io.enq.bits.xcpt_ae_if.poke(ae)
      for (i <- 0 until 8) {
        d.io.enq.bits.insts(i).poke(if (incoming(i).isRvc) 1 else 3)
        d.io.enq.bits.exp_insts(i).poke(incoming(i).inst)
      }
      // Consume complete rows; hold partial rows until enough input arrives.
      val consume = ready && queue.size >= 4
      d.io.deq.ready.poke(consume)
      d.io.clear.poke(clear)
      d.observedTail.expect(BigInt(1) << tailIndex)
      tails += d.observedTail.peek().litValue
      d.io.deq.valid.expect(queue.nonEmpty.B)
      for (i <- 0 until 4) {
        val out = d.io.deq.bits.uops(i)
        out.valid.expect((i < queue.size).B)
        if (i < queue.size) {
          val expected = queue(i)
          out.bits.inst.expect(expected.inst)
          out.bits.is_rvc.expect(expected.isRvc.B)
          out.bits.edge_inst.expect(expected.edge.B)
          out.bits.taken.expect(expected.taken.B)
          out.bits.ftq_idx.expect(expected.ftq)
          out.bits.xcpt_pf_if.expect(expected.pf.B)
          out.bits.xcpt_ae_if.expect(expected.ae.B)
        }
      }
      val enqReady = d.io.enq.ready.peek().litValue == 1
      if (valid && !enqReady && !clear) stalls += 1
      if (!valid) invalid += 1
      if (clear) {
        queue.clear()
        tailIndex = 0
        cleared += 1
      } else {
        if (consume) (0 until 4).foreach(_ => queue.dequeue())
        if (valid && enqReady) {
          val lanes = (0 until 8).filter(i => (mask & (1 << i)) != 0)
          lanes.foreach(i => queue.enqueue(incoming(i)))
          tailIndex = (tailIndex + lanes.size) % 16
          accepted += 1
          if (raw != mask && mask != 0) truncated += 1
          if (consume) simultaneous += 1
        }
      }
      d.clock.step()
      cycle += 1
    }

    // Advance one slot at a time to exercise every circular tail position.
    for (_ <- 0 until 64) {
      step(1, 1, valid = true, ready = true)
    }
    assert(tails.size == 16, s"missed circular tail positions: ${tails.size}")
    for (mask <- 0 until 256) {
      step(mask, mask, valid = true, ready = cycle % 19 >= 11,
        clear = cycle % 61 == 60)
    }
    for (raw <- 0 until 256; cutoff <- -1 until 8) {
      val mask = raw & ((1 << (cutoff + 1)) - 1)
      // First admit each pair to an empty FB, then test the same pair with
      // concurrent row retirement and/or backpressure.
      step(0, 0, valid = false, ready = false, clear = true)
      step(raw, mask, valid = true, ready = false)
      step(raw, mask, valid = true, ready = cycle % 3 != 0)
    }
    val random = new scala.util.Random(0x5241574dL)
    for (_ <- 0 until 1000) {
      val raw = random.nextInt(256)
      val cutoff = random.nextInt(9) - 1
      step(raw, raw & ((1 << (cutoff + 1)) - 1), valid = random.nextBoolean(),
        ready = random.nextBoolean(), clear = cycle % 97 == 96)
    }
    for (_ <- 0 until 8) step(0, 0, valid = false, ready = true)
    step(0, 0, valid = false, ready = false, clear = true)
    step(0, 0, valid = false, ready = false)
    assert(accepted > 0 && truncated > 0 && stalls > 0 && simultaneous > 0 && cleared > 0 && invalid > 0)
    println(s"PASS: FB raw-mask ranks, one-hot writes and output queue; 256 raw masks x 9 cutoffs, " +
      s"16 tails, $cycle cycles, $accepted accepted, $truncated nonempty truncations, " +
      s"$stalls stalls, $simultaneous simultaneous enq/deq, $cleared clears, $invalid invalid cycles")
  }
}
