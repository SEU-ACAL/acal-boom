package boom.fdip.ifu.bpd

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import boom.fdip.ifu.FtqParameters
import boom.fdip.ifu.bpd.tage.{BoomTageParams, TageBranchPredictor}

/** sbt 'boom/Test/runMain boom.fdip.ifu.bpd.PhrFoldedHistoryCheck' */
object PhrFoldedHistoryCheck {
  private val customGeometry = sys.props.get("folded.customGeometry").contains("true")
  private val ftqEntries = sys.props.get("folded.ftqEntries").map(_.toInt).getOrElse(4)
  private val ringSize = 119 + 2 * ftqEntries
  private val tage = if (customGeometry) BoomTageParams(tableInfo = Seq(
    (512, 1, 10), (512, 8, 10), (1024, 9, 10),
    (2048, 11, 10), (512, 32, 10), (1024, 119, 10))) else BoomTageParams()
  private val baseParameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8, globalHistoryLength = 119,
      ftq = FtqParameters(ftqEntries), bpd = BoomBpdParams(tage = tage,
        phr = BoomPHRParams(useFoldedHistory = true))))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("folded-phr-test")))))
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

  private class Algebra extends PHRModule with PhrHelpers {
    val io = IO(new Bundle {
      val history = Input(UInt(119.W))
      val hash = Input(UInt(12.W))
    })
    for (length <- Seq(1, 2, 4, 8, 9, 10, 11, 13, 16, 32, 119);
         width <- Seq(1, 2, 3, 4, 9, 10, 11)) {
      val base = computeFoldedHist(io.history, length, width)
      val oldest = io.history(length - 1, length - (length min PHRShamt))
      val updated = updateFoldedHist(base, oldest, io.hash, length, width)
      val reference = computeFoldedHist((io.history << PHRShamt) ^ io.hash, length, width)
      assert(updated === reference, s"incremental fold L=$length W=$width")
    }
  }

  private class ObservedPHR extends PHR {
    val lookupPointer = IO(Output(UInt(PHRPtrWidth.W)))
    lookupPointer := s0Ptr.value
    for ((info, i) <- foldedHistoryInfos.zipWithIndex) {
      assert(io.s0_foldedPhr.folds(i) ===
        computeFoldedHist(io.s0_phr, info.historyLength, info.foldedWidth),
        s"PHR lookup fold L=${info.historyLength} W=${info.foldedWidth}")
      when(io.train.bpuTrain.valid) {
        assert(io.train_foldedPhr.folds(i) ===
          computeFoldedHist(io.train_phr, info.historyLength, info.foldedWidth))
      }
    }
  }

  private class ObservedTage extends TageBranchPredictor {
    for ((rows, length, tagWidth) <- params.tableInfo; table = params.tableInfo.indexOf((rows, length, tagWidth))) {
      val s0Reference = compute_tag_and_hash(s0_idx, io.s0_ghist, tagWidth, rows, length)
      val s1Reference = compute_tag_and_hash(s1_idx, s1_ghist, tagWidth, rows, length)
      val trainReference = compute_tag_and_hash(t0_idx, t0_ghist, tagWidth, rows, length)
      when(io.s0_valid) {
        assert(s0_hash(table)._1 === s0Reference._1)
        for (way <- 0 until TageNways) assert(tables(table).io.readReq(way).bits.setIdx === s0Reference._1)
      }
      when(s1_valid) {
        assert(s1_hashIdx(table) === s1Reference._1)
        for (slot <- 0 until l1btbParameters.nWays)
          assert(s1_tag(slot)(table) === (s1Reference._2 ^ io.fromBtb.s1_position(slot)))
      }
      when(io.train.valid) {
        assert(t0_hash(table)._1 === trainReference._1)
        assert(t0_hash(table)._2 === trainReference._2)
      }
    }
  }

  private class Harness extends PHRModule with PhrHelpers {
    val phr = Module(new ObservedPHR)
    val tage = Module(new ObservedTage)
    val io = IO(new Bundle {
      val s0Fire = Input(Bool())
      val s1Fire = Input(Bool())
      val s1Train = Input(new PhrS1Train)
      val train = Input(new PhrTrain)
      val pc = Input(UInt(vaddrBitsExtended.W))
      val positions = Input(Vec(l1btbParameters.nWays, UInt(log2Ceil(fetchBytes).W)))
      val history = Output(UInt(globalHistoryLength.W))
      val trainHistory = Output(UInt(globalHistoryLength.W))
      val pointer = Output(UInt(PHRPtrWidth.W))
      val meta = Output(new PhrMeta)
      val folds = Output(new PhrFoldedHistories)
    })
    phr.io.s0_fire := io.s0Fire
    phr.io.s1_fire := io.s1Fire
    phr.io.s2_fire := io.train.s2.valid
    phr.io.s1Train := io.s1Train
    phr.io.train := io.train
    tage.io.fromBtb := 0.U.asTypeOf(tage.io.fromBtb)
    tage.io.train := 0.U.asTypeOf(tage.io.train)
    tage.io.s0_valid := io.s0Fire
    tage.io.s0_pc := io.pc
    tage.io.s0_ghist := phr.io.s0_phr
    tage.io.s0_foldedPhr := phr.io.s0_foldedPhr
    tage.io.fromBtb.s1_position := io.positions
    tage.io.train_foldedPhr := phr.io.train_foldedPhr
    tage.io.train.valid := io.train.bpuTrain.valid
    tage.io.train.bits.startPc := io.train.bpuTrain.bits.startPc
    tage.io.train.bits.phr := phr.io.train_phr
    // Hash alignment is checked even when there is no eligible table write.
    io.history := phr.io.s0_phr
    io.trainHistory := phr.io.train_phr
    io.pointer := phr.lookupPointer
    io.meta := phr.io.phrMeta
    io.folds := phr.io.s0_foldedPhr
  }

  private val mask = (BigInt(1) << 119) - 1
  private def fold(history: BigInt, length: Int, width: Int): BigInt =
    (0 until length).foldLeft(BigInt(0))((value, bit) => value ^ (((history >> bit) & 1) << (bit % width)))
  private case class Snapshot(history: BigInt, pointer: Int, flag: Boolean = false)
  private case class Outcome(taken: Boolean, pc: BigInt, target: BigInt)
  private def pathHash(outcome: Outcome): BigInt =
    ((((outcome.pc >> 1) & 0x1ff) << 4) ^ ((outcome.target >> 2) & 0x7fff)) & 0xfff
  private def update(snapshot: Snapshot, outcome: Outcome): Snapshot =
    if (outcome.taken) Snapshot(((snapshot.history << 2) ^ pathHash(outcome)) & mask,
      (snapshot.pointer + ringSize - 2) % ringSize, snapshot.flag ^ (snapshot.pointer < 2)) else snapshot
  private def pokeMeta(meta: PhrMeta, snapshot: Snapshot): Unit = {
    meta.ptr.value.poke(snapshot.pointer)
    meta.ptr.flag.poke(snapshot.flag)
    meta.phrLowBits.poke(snapshot.history & 0x3ff)
  }

  private def checkPipeline(): Unit = simulate(new Harness) { d =>
    val random = new scala.util.Random(0x504852L)
    var current = Snapshot(0, 0)
    var stage1 = Option.empty[Snapshot]
    var stage2 = Option.empty[Snapshot]
    var checkpoints = Vector(current)
    var cycles = 0
    var redirects = 0
    var overrides = 0
    var training = 0
    var wraps = 0
    def saveCheckpoint(snapshot: Snapshot, flush: Boolean, accepted: Boolean): Unit = {
      checkpoints = if (flush) {
        if (accepted) Vector(snapshot) else Vector.empty
      } else if (accepted) {
        (checkpoints :+ snapshot).takeRight(3)
      } else checkpoints
    }
    def outcome(taken: Boolean): Outcome = Outcome(taken,
      BigInt("80000000", 16) + random.nextInt(8192) * 2,
      BigInt("80000000", 16) + random.nextInt(32768) * 2)
    def cycle(s0: Boolean, s1: Option[Outcome] = None, s2: Option[Outcome] = None,
              redirect: Option[(Snapshot, Outcome)] = None, train: Option[Snapshot] = None): Unit = {
      zeroInputs(d.io)
      d.io.s0Fire.poke(s0)
      d.io.s1Fire.poke(s1.nonEmpty)
      d.io.pc.poke(BigInt("80000000", 16) + random.nextInt(32768) * 2)
      d.io.positions.foreach(_.poke(random.nextInt(8)))
      s1.foreach { result =>
        assert(stage1.nonEmpty)
        d.io.meta.ptr.value.expect(stage1.get.pointer)
        d.io.meta.phrLowBits.expect(stage1.get.history & 0x3ff)
        d.io.s1Train.valid.poke(true)
        d.io.s1Train.taken.poke(result.taken)
        d.io.s1Train.cfiPc.poke(result.pc)
        d.io.s1Train.target.poke(result.target)
      }
      s2.foreach { result =>
        assert(stage2.nonEmpty)
        d.io.train.s2.valid.poke(true)
        pokeMeta(d.io.train.s2.phrMeta, stage2.get)
        d.io.train.s2.prediction.taken.poke(result.taken)
        d.io.train.s2.cifPc.poke(result.pc)
        d.io.train.s2.prediction.target.poke(result.target)
        overrides += 1
      }
      redirect.foreach { case (checkpoint, result) =>
        d.io.train.redirect.valid.poke(true)
        pokeMeta(d.io.train.redirect.bits.phrMeta, checkpoint)
        d.io.train.redirect.bits.taken.poke(result.taken)
        d.io.train.redirect.bits.cfiPc.poke(result.pc)
        d.io.train.redirect.bits.target.poke(result.target)
        redirects += 1
      }
      train.foreach { checkpoint =>
        d.io.train.bpuTrain.valid.poke(true)
        pokeMeta(d.io.train.bpuTrain.bits.bpuTrainPhrMeta, checkpoint)
        d.io.train.bpuTrain.bits.startPc.poke(BigInt("80000000", 16) + random.nextInt(1024) * 2)
        d.io.train.bpuTrain.bits.bpuTraincfi.taken.poke(random.nextBoolean())
        d.io.train.bpuTrain.bits.bpuTraincfi.target.poke(BigInt("80001000", 16))
        assert(d.io.trainHistory.peek().litValue == checkpoint.history,
          s"train checkpoint cycle=$cycles checkpoint=$checkpoint current=$current redirect=$redirect s2=$s2")
        d.io.trainHistory.expect(checkpoint.history)
        training += 1
      }
      val selected = redirect.map { case (base, result) => update(base, result) }
        .orElse(s2.map(update(stage2.get, _))).orElse(s1.map(update(stage1.get, _))).getOrElse(current)
      d.io.history.expect(selected.history)
      d.io.pointer.expect(selected.pointer)
      for ((info, i) <- d.foldedHistoryInfos.zipWithIndex)
        d.io.folds.folds(i).expect(fold(selected.history, info.historyLength, info.foldedWidth))
      if (s1.exists(_.taken) && stage1.exists(_.pointer < 2)) wraps += 1
      d.clock.step()
      val flush = redirect.nonEmpty || s2.nonEmpty
      stage2 = if (flush) None else if (s1.nonEmpty) stage1 else stage2
      stage1 = if (s0) Some(selected) else if (flush || s1.nonEmpty) None else stage1
      current = selected
      saveCheckpoint(selected, flush, s0)
      cycles += 1
    }
    zeroInputs(d.io)
    d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
    // Consecutive taken updates traverse the entire non-power-of-two ring.
    cycle(true)
    for (_ <- 0 until 150) cycle(true, Some(outcome(true)))
    cycle(false, Some(outcome(false)))
    cycle(false)
    // Hold S1, then hold S2 through bubbles before correcting its prediction.
    // The outgoing bits must remain paired with their folded checkpoint.
    for (taken <- Seq(false, true)) {
      cycle(true)
      cycle(false)
      cycle(false)
      cycle(false, Some(outcome(true)))
      cycle(false)
      cycle(false)
      cycle(true, s2 = Some(outcome(taken)))
    }
    // Explicit direction undo/insert, target correction, bubbles and priority.
    for (first <- Seq(false, true); corrected <- Seq(false, true)) {
      cycle(true)
      val base = stage1.get
      cycle(true, Some(outcome(first)))
      cycle(true, Some(outcome(true)), Some(outcome(corrected)), train = Some(base))
      cycle(true, Some(outcome(false)))
      cycle(true, Some(outcome(true)), Some(outcome(true)),
        redirect = Some(current -> outcome(false)), train = Some(current))
    }
    for (_ <- 0 until 1600) {
      val takeS1 = stage1.nonEmpty && random.nextInt(5) != 0
      val s1 = if (takeS1) Some(outcome(random.nextBoolean())) else None
      val s2 = if (stage2.nonEmpty && random.nextInt(3) == 0) Some(outcome(random.nextBoolean())) else None
      val redirect = if (checkpoints.nonEmpty && random.nextInt(17) == 0)
        Some(checkpoints(random.nextInt(checkpoints.size)) -> outcome(random.nextBoolean())) else None
      val train = if (checkpoints.nonEmpty && random.nextBoolean())
        Some(checkpoints(random.nextInt(checkpoints.size))) else None
      cycle((takeS1 || stage1.isEmpty || s2.nonEmpty || redirect.nonEmpty) && random.nextInt(6) != 0,
        s1, s2, redirect, train)
    }
    cycle(false)
    assert(redirects > 50 && overrides > 50 && training > 500 && wraps > 1)
    println(s"PASS: PHR/TAGE full-history equivalence ($cycles cycles, $redirects redirects, " +
      s"$overrides overrides, $training train checkpoints, $wraps S1 wraps, " +
      s"custom=$customGeometry, ringSize=$ringSize)")
  }

  def main(args: Array[String]): Unit = {
    simulate(new Algebra) { d =>
      val random = new scala.util.Random(0x464f4c44L)
      d.io.history.poke(0); d.io.hash.poke(0)
      d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
      for (_ <- 0 until 1024) {
        d.io.history.poke(BigInt(119, random)); d.io.hash.poke(random.nextInt(4096)); d.clock.step()
      }
    }
    println("PASS: 77 fold geometries x 1024 seeded histories, including L<shift and L<=W")
    checkPipeline()
  }
}
