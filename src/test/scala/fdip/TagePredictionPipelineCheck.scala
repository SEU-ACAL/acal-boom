package boom.fdip.ifu.bpd.tage

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import boom.fdip.ifu.BranchAttribute
import boom.fdip.ifu.bpd.BoomBpdParams

/** sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TagePredictionPipelineCheck' */
object TagePredictionPipelineCheck {
  private val testParams = BoomTageParams(tableInfo = Seq(
    (16, 4, 10), (16, 8, 10), (16, 13, 10),
    (16, 16, 10), (16, 32, 10), (16, 119, 10)))
  private val baseParameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8,
      globalHistoryLength = 119, bpd = BoomBpdParams(tage = testParams)))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("tage-pipeline-test")))))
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

  private class Probe extends TageBranchPredictor {
    val seed = IO(Input(Vec(TageTables, Valid(new TageTableWriteReq(16)))))
    tables.zip(seed).foreach { case (table, write) => table.io.writeReq := write }
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  private case class Lookup(pcOffset: Int, history: Int, positions: Seq[Int],
    providers: Seq[Int], conditional: Boolean = true, valid: Boolean = true)

  def main(args: Array[String]): Unit = simulate(new Probe) { d =>
    zeroInputs(d.io); zeroInputs(d.seed)
    d.reset.poke(true); d.clock.step(2); d.reset.poke(false); d.clock.step(16)

    val tags = Seq(1, 9, 3, 11, 5, 7)
    val counters = Seq(6, 0, 1, 7, 5, 2)
    // Rows 0 and 1 correspond to histories 0 and 1. Strong counters make
    // provider selection independent of the use-alt-on-new-allocation policy.
    for (history <- 0 to 1) {
      for (table <- tags.indices) {
        val write = d.seed(table)
        val way = table % 2
        write.valid.poke(true)
        write.bits.setIdx.poke(history)
        write.bits.wayMask(way).poke(true)
        write.bits.writeEntry(way).poke(true)
        write.bits.entry(way).valid.poke(true)
        write.bits.entry(way).tag.poke(tags(table) ^ (if (history == 1) 3 else 0))
        write.bits.entry(way).ctr.poke(if (history == 1) 7 - counters(table) else counters(table))
      }
      d.clock.step()
    }
    zeroInputs(d.seed)

    val requests = Seq(
      Lookup(0, 0, Seq(1, 3, 5, 7), Seq(0, 2, 4, 5)),
      Lookup(32, 0, Seq(0, 2, 4, 6), Seq(0, 2, 4, 5)),
      Lookup(0, 1, Seq(9, 11, 5, 7), Seq(1, 3, 4, 5)),
      Lookup(0, 0, Seq(7, 5, 3, 1), Seq(5, 4, 2, 0)),
      Lookup(0, 0, Seq(1, 3, 5, 7), Seq(0, 2, 4, 5), conditional = false),
      Lookup(0, 0, Seq(0, 0, 0, 0), Seq(0, 0, 0, 0), valid = false),
      Lookup(0, 1, Seq(7, 5, 3, 1), Seq(5, 4, 2, 0)))

    for (cycle <- 0 until requests.size + 2) {
      zeroInputs(d.io)
      requests.lift(cycle).foreach { req =>
        d.io.s0_valid.poke(req.valid)
        d.io.s0_pc.poke(BigInt("80000000", 16) + req.pcOffset)
        d.io.s0_ghist.poke(req.history)
        // Keep both history interfaces consistent: folded lookup is now the
        // default, while the seeded rows/tags describe the same raw history.
        d.io.s0_foldedPhr.foldedHistoryInfos.zip(d.io.s0_foldedPhr.folds).foreach {
          case (info, fold) =>
            val mask = (BigInt(1) << info.foldedWidth) - 1
            val value = (0 until info.historyLength by info.foldedWidth)
              .map(shift => (BigInt(req.history) >> shift) & mask).reduce(_ ^ _)
            fold.poke(value)
        }
      }
      requests.lift(cycle - 1).foreach { req =>
        req.positions.zipWithIndex.foreach { case (position, slot) =>
          d.io.fromBtb.s1_position(slot).poke(position)
        }
      }
      requests.lift(cycle - 2).foreach { req =>
        req.positions.zipWithIndex.foreach { case (position, slot) =>
          val branch = d.io.fromBtb.results(slot)
          branch.valid.poke(req.valid)
          branch.bits.cfiPosition.poke(position)
          branch.bits.attribute.branchType.poke(
            if (!req.valid) BranchAttribute.BranchType.None.litValue
            else if (req.conditional) BranchAttribute.BranchType.Conditional.litValue
            else if (slot < 2) BranchAttribute.BranchType.Direct.litValue
            else BranchAttribute.BranchType.Indirect.litValue)
          branch.bits.attribute.rasAction.poke(
            if (!req.conditional && slot == 1) 2 else if (!req.conditional && slot == 2) 1 else 0)
          val hit = req.valid && req.conditional
          d.io.meta.provider(slot).valid.expect(hit.B)
          d.io.tage_pred.taken(slot).valid.expect(hit.B)
          d.io.tage_pred.selectedEntry(slot).valid.expect(hit.B)
          if (hit) {
            val provider = req.providers(slot)
            val ctr = if (req.history == 1) 7 - counters(provider) else counters(provider)
            d.io.meta.provider(slot).bits.expect(provider)
            d.io.meta.provider_wayMask(slot).expect(1 << (provider % 2))
            val observedCtr = d.io.meta.provider_ctr(slot).peek().litValue
            assert(observedCtr == ctr,
              s"cycle=$cycle slot=$slot provider=$provider: provider ctr=$observedCtr, expected=$ctr; selected ctr=${d.io.tage_pred.selectedEntry(slot).ctr.peek().litValue}")
            d.io.tage_pred.taken(slot).bits.expect((ctr >= 4).B)
            d.io.tage_pred.selectedEntry(slot).tableIdx.expect(provider)
            d.io.tage_pred.selectedEntry(slot).ctr.expect(ctr)
            d.io.tage_pred.selectedEntry(slot).idx.expect(req.history)
            d.io.tage_pred.selectedEntry(slot).ghist.expect(req.history)
          }
        }
      }
      d.clock.step()
    }
    println("PASS: TAGE S1 hits across all six tables, both ways and BTB slots; S2 PC/history alignment, unconditional gating and bubbles")
  }
}
