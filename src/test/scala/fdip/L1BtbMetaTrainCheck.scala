package boom.fdip.ifu.bpd.l1btb

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util._
import _root_.circt.stage.ChiselStage
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import boom.fdip.ifu.BranchAttribute

/** sbt 'boom/Test/runMain boom.fdip.ifu.bpd.l1btb.L1BtbMetaTrainCheck <rtl-dir>' */
object L1BtbMetaTrainCheck {
  private val baseParameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8,
      globalHistoryLength = 119))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("btb-meta-test")))))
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

  private class Probe extends L1BTB {
    val probe = IO(new Bundle {
      val hit = Output(Vec(nWays, Bool()))
      val cfiHit = Output(Bool())
      val priorHit = Output(Vec(nWays, Bool()))
      val entryWrite = Output(Vec(nWays, Bool()))
      val ctrWrite = Output(Vec(nWays, Bool()))
      val ctr = Output(Vec(nWays, UInt(2.W)))
      val baseCtr = Output(Vec(nWays, UInt(2.W)))
      val candidateMask = Output(UInt(nWays.W))
      val victim = Output(UInt(log2Ceil(nWays).W))
      val readCtr = Output(Vec(nWays, UInt(2.W)))
      val readValid = Output(Vec(nWays, Bool()))
      val readHit = Output(Vec(nWays, Bool()))
    })
    probe.hit := t1_blockHits
    probe.cfiHit := t1_cfiHit
    probe.priorHit := t1_priorHits
    probe.entryWrite := t1_entryWrite
    probe.ctrWrite := t1_needUpdateCtr
    probe.ctr := t1_updateCtr
    probe.baseCtr := t1_baseCtr
    probe.candidateMask := t1_candidateMask
    probe.victim := replacementWay
    probe.readCtr := s1_req_rcnt
    probe.readValid := s1_req_valid
    probe.readHit := s1_hits
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = {
    require(args.length == 1, "provide an isolated RTL output directory")
    val rtlDir = new java.io.File(args(0)).getCanonicalFile
    rtlDir.mkdirs()
    val conf = new java.io.File(rtlDir, "btb.mems.conf")
    ChiselStage.emitSystemVerilogFile(new L1BTB, Array("--target-dir", rtlDir.toString, "--split-verilog"),
      Array("--repl-seq-mem", "--repl-seq-mem-file=" + conf.toString))
    val source = scala.io.Source.fromFile(conf)
    val memories = try source.getLines().filter(_.startsWith("name ")).toSeq finally source.close()
    require(memories.size == 2 && memories.forall { line =>
      val tokens = line.split("\\s+").grouped(2).map(a => a(0) -> a(1)).toMap
      tokens("ports").split(',').toSet == Set("write", "read") ||
        tokens("ports").split(',').toSet == Set("mwrite", "read")
    },
      s"BTB entries and counters must each have one write and one read port: $memories")

    simulate(new Probe) { d =>
      val pc = BigInt("80000000", 16)
      def resetBtb(): Unit = {
        zeroInputs(d.io)
        d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
        d.clock.step(260)
      }
      def train(position: Int = 5, taken: Boolean = true, mispredict: Boolean = false,
        cfiValid: Boolean = true, startPc: BigInt = pc): Unit = {
        zeroInputs(d.io)
        d.io.train.valid.poke(true)
        d.io.train.bits.startPc.poke(startPc)
        d.io.train.bits.cfi.valid.poke(cfiValid)
        d.io.train.bits.cfi.position.poke(position)
        d.io.train.bits.cfi.taken.poke(taken)
        d.io.train.bits.cfi.mispredict.poke(mispredict)
        d.io.train.bits.cfi.target.poke(pc + 128)
        d.io.train.bits.cfi.attribute.branchType.poke(BranchAttribute.BranchType.Conditional.litValue)
      }
      def meta(way: Int, position: Int, ctr: Int = 1,
        valid: Boolean = true, hit: Boolean = true): Unit = {
        val m = d.io.train.bits.btbMeta(way)
        m.valid.poke(valid); m.bits.hit.poke(hit)
        m.bits.position.poke(position); m.bits.ctr.poke(ctr)
        m.bits.attribute.branchType.poke(BranchAttribute.BranchType.Conditional.litValue)
      }

      // Empty ways must remain invalid even when the read itself is enabled.
      resetBtb()
      d.io.f0_pc.poke(pc); d.io.f0_valid.poke(true); d.clock.step()
      for (way <- 0 until 4) {
        d.probe.readValid(way).expect(false.B)
        d.probe.readHit(way).expect(false.B)
        d.io.s1_position(way).expect(0)
      }

      // Read-first SRAM data and validity must describe the same pre-write
      // state when the first allocation and a lookup share an edge.
      train(mispredict = true); d.clock.step()
      val concurrentWay = d.probe.victim.peek().litValue.toInt
      d.probe.entryWrite(concurrentWay).expect(true.B)
      d.io.train.valid.poke(false)
      d.io.f0_pc.poke(pc); d.io.f0_valid.poke(true); d.clock.step()
      for (way <- 0 until 4) {
        d.probe.readValid(way).expect(false.B)
        d.probe.readHit(way).expect(false.B)
        d.io.s1_position(way).expect(0)
      }
      d.clock.step()
      for (way <- 0 until 4) {
        d.probe.readValid(way).expect((way == concurrentWay).B)
        d.probe.readHit(way).expect((way == concurrentWay).B)
        d.io.s1_position(way).expect(if (way == concurrentWay) 5 else 0)
      }
      d.clock.step()
      for (way <- 0 until 4) d.io.resp(way).valid.expect((way == concurrentWay).B)
      d.io.resp(concurrentWay).bits.target.expect(pc + 128)

      // A set hit with the wrong tag must not expose its stored position.
      d.io.f0_pc.poke(pc + 256 * 16); d.clock.step()
      for (way <- 0 until 4) {
        d.probe.readValid(way).expect((way == concurrentWay).B)
        d.probe.readHit(way).expect(false.B)
        d.io.s1_position(way).expect(0)
      }
      d.io.f0_valid.poke(false); d.clock.step()
      for (way <- 0 until 4) d.probe.readValid(way).expect(false.B)

      // Reset clears validity even though the allocated SRAM word remains.
      resetBtb()
      d.io.f0_pc.poke(pc); d.io.f0_valid.poke(true); d.clock.step(2)
      for (way <- 0 until 4) {
        d.probe.readValid(way).expect(false.B)
        d.io.resp(way).valid.expect(false.B)
        d.io.s1_position(way).expect(0)
      }

      // Metadata supplies hit and counter even when no physical entry was allocated.
      resetBtb()
      train(); meta(2, 5); d.clock.step()
      d.probe.hit(2).expect(true.B); d.probe.cfiHit.expect(true.B)
      d.probe.entryWrite(2).expect(false.B)
      d.probe.baseCtr(2).expect(1); d.probe.ctr(2).expect(2)
      // Consecutive updates with the same prediction snapshot use the latest bypass.
      d.clock.step(); d.probe.baseCtr(2).expect(2); d.probe.ctr(2).expect(3)
      d.clock.step(); d.probe.baseCtr(2).expect(3); d.probe.ctr(2).expect(3)
      train(taken = false); meta(2, 5); d.clock.step()
      d.probe.ctr(2).expect(2)
      train(); meta(2, 5, valid = false); d.clock.step()
      d.probe.hit(2).expect(false.B); d.probe.ctrWrite(2).expect(false.B)
      train(); meta(2, 5, hit = false); d.clock.step()
      d.probe.hit(2).expect(false.B); d.probe.ctrWrite(2).expect(false.B)

      // Earlier executed conditionals train NT; later and pre-start entries do not.
      resetBtb()
      train(startPc = pc + 6); meta(0, 1); meta(1, 3, 2); meta(2, 5); meta(3, 7)
      d.clock.step()
      d.probe.ctrWrite(0).expect(false.B)
      d.probe.priorHit(1).expect(true.B); d.probe.ctr(1).expect(1)
      d.probe.ctr(2).expect(2); d.probe.ctrWrite(3).expect(false.B)
      // Keep t1 CFI validity independent of the next t0 request.
      train(cfiValid = false); meta(1, 3, 2); meta(2, 7, 2)
      d.probe.ctrWrite(3).expect(false.B)
      d.clock.step()
      train(cfiValid = true)
      d.probe.priorHit(2).expect(true.B); d.probe.ctr(2).expect(1)

      // Miss metadata is not physical invalidity. Consecutive allocations fill
      // distinct empty ways, then full-set LRU respects earlier metadata hits.
      resetBtb()
      var allocatedWays = Set.empty[Int]
      for (_ <- 0 until 4) {
        train(mispredict = true); d.clock.step()
        val victim = d.probe.victim.peek().litValue.toInt
        assert(!allocatedWays(victim), "allocation replaced a valid way while an empty way remained")
        for (way <- 0 until 4) d.probe.entryWrite(way).expect((way == victim).B)
        allocatedWays += victim
      }
      d.io.train.valid.poke(false); d.clock.step()
      train(position = 7, mispredict = true)
      for (way <- 0 until 3) meta(way, way + 1)
      d.clock.step()
      d.probe.candidateMask.expect(8); d.probe.entryWrite(3).expect(true.B)

      // Attribute repair writes the way reported as a hit in metadata.
      resetBtb()
      train(mispredict = true); meta(2, 5)
      d.io.train.bits.btbMeta(2).bits.attribute.branchType.poke(BranchAttribute.BranchType.Direct.litValue)
      d.clock.step()
      d.probe.cfiHit.expect(true.B); d.probe.entryWrite(2).expect(true.B)

      // An allocated entry remains visible through the unchanged prediction port.
      resetBtb()
      train(mispredict = true); d.clock.step()
      val allocatedWay = d.probe.victim.peek().litValue.toInt
      d.probe.entryWrite(allocatedWay).expect(true.B)
      d.io.train.valid.poke(false); d.clock.step()
      d.io.f0_pc.poke(pc); d.io.f0_valid.poke(true); d.clock.step(2)
      d.io.resp(allocatedWay).valid.expect(true.B)
      d.io.resp(allocatedWay).bits.cfiPosition.expect(5)
      d.io.resp(allocatedWay).bits.target.expect(pc + 128)
      d.io.meta(allocatedWay).valid.expect(true.B); d.io.meta(allocatedWay).bits.hit.expect(true.B)
      d.io.meta(allocatedWay).bits.ctr.expect(2)

      // Fill every folded slot and update all counter ways in the same cycle.
      // Each earlier conditional is NT and the final CFI is taken.
      resetBtb()
      val expectedCounters = (0 until 4).map { slot =>
        val start = pc + slot * 16
        train(position = 7, startPc = start)
        for (way <- 0 until 4) meta(way, 2 * way + 1, (slot + way) % 4)
        d.clock.step()
        val expected = (0 until 4).map { way =>
          val old = (slot + way) % 4
          if (way == 3) (old + 1) min 3 else (old - 1) max 0
        }
        for (way <- 0 until 4) {
          d.probe.ctrWrite(way).expect(true.B)
          d.probe.ctr(way).expect(expected(way))
        }
        d.io.train.valid.poke(false); d.clock.step()
        expected
      }
      for (slot <- Seq(3, 0, 2, 1, 0, 3)) {
        d.io.f0_valid.poke(true)
        d.io.f0_pc.poke(pc + slot * 16)
        d.clock.step()
        for (way <- 0 until 4) d.probe.readCtr(way).expect(expectedCounters(slot)(way))
      }
    }
    println("PASS: L1 BTB metadata training, per-way read validity, concurrent allocation/read, reset, tag-miss positions, counter forwarding, stage alignment, allocation and 1R1W SRAM ports")
  }
}
