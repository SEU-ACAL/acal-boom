package boom.fdip.ifu.bpd.tage

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import boom.fdip.ifu.BranchAttribute
import boom.fdip.ifu.bpd.{BoomBpdParams, BoomPHRParams, HasPhrParameters}

/** Run with: sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TageUsefulBypassCheck'. */
object TageUsefulBypassCheck {
  private val bypassEntries = sys.props.get("tage.bypassEntries").map(_.toInt).getOrElse(4)
  private val baseParameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8,
      globalHistoryLength = 119,
      bpd = BoomBpdParams(tage = BoomTageParams(writeBypassEntries = bypassEntries),
        phr = BoomPHRParams(useFoldedHistory = sys.props.get("tage.foldedHistory").contains("true")))))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("tage-test")))))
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

  private class Probe extends TageBranchPredictor with HasPhrParameters {
    val probe = IO(new Bundle {
      val providerU = Output(Vec(2, UInt(2.W)))
      val providerCtr = Output(UInt(3.W))
      val newCtr = Output(Vec(TageNways, UInt(3.W)))
      val index = Output(UInt(log2Ceil(params.tableInfo.head._1).W))
      val tag = Output(Vec(TageNways, UInt(TageTagWidth.W)))
      val trainValid = Output(Bool())
      val entryWrite = Output(Vec(TageNways, Bool()))
      val usefulWrite = Output(Vec(TageNways, Bool()))
      val u = Output(Vec(TageNways, UInt(2.W)))
      val clear = Output(Valid(UInt(10.W)))
      val allocateWay = Output(UInt(TageNways.W))
      val nextSlot = Output(UInt((log2Ceil(params.writeBypassEntries) max 1).W))
    })
    probe.providerU := VecInit(t1_providerU.take(2))
    probe.providerCtr := t1_providerCtr(0)
    probe.newCtr := VecInit(tables.head.io.writeReq.bits.entry.map(_.ctr))
    probe.index := tables.head.io.writeReq.bits.setIdx
    probe.tag := VecInit(tables.head.io.writeReq.bits.entry.map(_.tag))
    probe.trainValid := t1_valid
    probe.entryWrite := tables.head.io.writeEntryAccepted
    probe.usefulWrite := tables.head.io.writeUsefulAccepted
    probe.u := tables.head.io.writeReq.bits.u
    probe.clear := tables.head.io.clearUseful
    probe.allocateWay := t1_allocateWayMask
    probe.nextSlot := bypassWritePtr

    // Independent shift-FIFO reference checks event retention, wraparound,
    // per-way invalidation, and aging against the physical ring each cycle.
    val reference = RegInit(VecInit(Seq.fill(params.writeBypassEntries)(
      0.U.asTypeOf(new TageWriteBypass))))
    val aged = WireInit(reference)
    for (event <- 0 until params.writeBypassEntries;
         table <- 0 until TageTables; way <- 0 until TageNways) {
      when(tables(table).io.clearUseful.valid && reference(event).valid(table)(way) &&
        reference(event).idx(table)(way) === tables(table).io.clearUseful.bits) {
        aged(event).uValid(table)(way) := true.B
        aged(event).u(table)(way) := 0.U
      }
    }
    reference := aged
    when(VecInit(tables.map(_.io.writeEntryAccepted.asUInt.orR)).asUInt.orR) {
      for (event <- 1 until params.writeBypassEntries) {
        reference(event) := aged(event - 1)
      }
      for (table <- 0 until TageTables; way <- 0 until TageNways) {
        val req = tables(table).io.writeReq.bits
        val accepted = tables(table).io.writeEntryAccepted(way)
        val clear = tables(table).io.clearUseful.valid &&
          req.setIdx === tables(table).io.clearUseful.bits
        reference(0).valid(table)(way) := accepted
        reference(0).idx(table)(way) := req.setIdx
        reference(0).tag(table)(way) := req.entry(way).tag
        reference(0).ctr(table)(way) := req.entry(way).ctr
        reference(0).uValid(table)(way) := tables(table).io.writeUsefulAccepted(way) ||
          (accepted && clear)
        reference(0).u(table)(way) := Mux(clear, 0.U, req.u(way))
      }
    }
    for (next <- 0 until params.writeBypassEntries;
         age <- 0 until params.writeBypassEntries;
         table <- 0 until TageTables; way <- 0 until TageNways) {
      val physical = (next + params.writeBypassEntries - 1 - age) % params.writeBypassEntries
      val actual = ctrWriteBypass(physical)
      val expected = reference(age)
      when(bypassWritePtr === next.U) {
        assert(actual.valid(table)(way) === expected.valid(table)(way))
        when(expected.valid(table)(way)) {
          assert(actual.idx(table)(way) === expected.idx(table)(way))
          assert(actual.tag(table)(way) === expected.tag(table)(way))
          assert(actual.ctr(table)(way) === expected.ctr(table)(way))
          assert(actual.uValid(table)(way) === expected.uValid(table)(way))
          when(expected.uValid(table)(way)) {
            assert(actual.u(table)(way) === expected.u(table)(way))
          }
        }
      }
    }
    // Check moved qualifiers against the original T1 expressions.
    for (idx <- t1_providerInfo.indices) {
      val provider = t1_tageMeta.provider(idx)
      val btb = t1_btbMeta(idx)
      val info = t1_providerInfo(idx)
      val normal = !t1_cfi.valid || btb.bits.position < t1_cfi.position
      val endCfi = t1_cfi.valid && t1_cfi.attribute.isConditional &&
        t1_cfi.position === btb.bits.position
      val btbCond = btb.valid && btb.bits.hit && btb.bits.attribute.isConditional &&
        btb.bits.position >= t1_instOffset
      val wayHits = reference.map { event =>
        VecInit((0 until TageNways).map { way =>
          provider.valid && t1_tageMeta.provider_wayMask(idx)(way) &&
            event.valid(provider.bits)(way) &&
            VecInit(event.idx.map(_(way)))(provider.bits) === t1_providerIdx(idx) &&
            event.tag(provider.bits)(way) === t1_providerTag(idx)
        })
      }
      val hits = VecInit(wayHits.map(_.asUInt.orR))
      val ctrValues = reference.zip(wayHits).map { case (event, hit) =>
        Mux1H(hit, (0 until TageNways).map(way => event.ctr(provider.bits)(way)))
      }
      val uWayHits = reference.zip(wayHits).map { case (event, hit) =>
        VecInit((0 until TageNways).map(way => hit(way) && event.uValid(provider.bits)(way)))
      }
      val uHits = VecInit(uWayHits.map(_.asUInt.orR))
      val uValues = reference.zip(uWayHits).map { case (event, hit) =>
        Mux1H(hit, (0 until TageNways).map(way => event.u(provider.bits)(way)))
      }
      when(t1_valid) {
        assert(t1_providerCtr(idx) === Mux(hits.asUInt.orR,
          Mux1H(PriorityEncoderOH(hits), ctrValues), t1_tageMeta.provider_ctr(idx)))
        assert(t1_providerU(idx) === Mux(uHits.asUInt.orR,
          Mux1H(PriorityEncoderOH(uHits), uValues), t1_tageMeta.provider_u(idx)))
        assert(info.tableOH === Mux(provider.valid, UIntToOH(provider.bits, TageTables), 0.U))
        assert(info.wayMask === t1_tageMeta.provider_wayMask(idx))
        assert(info.btbCondHit === btbCond)
        assert(info.normalEligible === (btbCond && normal))
        assert(info.endCfiEligible === (btbCond && endCfi))
        assert(info.usefulPositionEligible === (btbCond && (normal || endCfi)))
        assert(info.usefulAltEligible === (btbCond && (normal || endCfi) &&
          t1_tageMeta.alt_differs(idx)))
        assert(info.usefulCorrectEligible === (btbCond && (normal || endCfi) &&
          t1_tageMeta.alt_differs(idx) && Mux(endCfi,
            t1_tageMeta.provider_ctr(idx)(2) === t1_cfi.taken,
            !t1_tageMeta.provider_ctr(idx)(2))))
        val altNeed = provider.valid && t1_tageMeta.alt_differs(idx) &&
          (t1_tageMeta.provider_ctr(idx) === 3.U || t1_tageMeta.provider_ctr(idx) === 4.U)
        val providerNormal = provider.valid && btb.valid &&
          btb.bits.position >= t1_instOffset && normal
        val providerCfi = provider.valid && btb.valid && t1_cfi.valid &&
          btb.bits.position === t1_cfi.position
        assert(info.altOnNaIdx === Cat(provider.bits, t1_tageMeta.altConf(idx)))
        assert(info.incUseAltOnNa === (altNeed &&
          (providerNormal && t1_tageMeta.provider_ctr(idx)(2) =/= 0.U ||
            providerCfi && t1_tageMeta.provider_ctr(idx)(2) =/= t1_cfi.taken)))
        assert(info.decUseAltOnNa === (altNeed &&
          (providerNormal && t1_tageMeta.provider_ctr(idx)(2) === 0.U ||
            providerCfi && t1_tageMeta.provider_ctr(idx)(2) === t1_cfi.taken)))
        assert(t1_allocTableOH === Mux(t1_needAllocate && t1_canAllocate,
          UIntToOH(t1_allocateTableIdx, TageTables), 0.U))
      }
    }
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  private def pokeTrainHistory(d: Probe, history: BigInt): Unit = {
    d.io.train.bits.phr.poke(history)
    for ((info, i) <- d.foldedHistoryInfos.zipWithIndex) {
      val folded = (0 until info.historyLength).foldLeft(BigInt(0)) { (value, bit) =>
        value ^ (((history >> bit) & 1) << (bit % info.foldedWidth))
      }
      d.io.train_foldedPhr.folds(i).poke(folded)
    }
  }

  def main(args: Array[String]): Unit = simulate(new Probe) { d =>
    def resetPredictor(): Unit = {
      zeroInputs(d.io)
      d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
      d.clock.step(1024)
    }
    def setup(pc: BigInt = BigInt("80000000", 16), way: Int = 0, u: Int = 0,
      useful: Boolean = true, position: Int = 1): Unit = {
      zeroInputs(d.io)
      d.io.train.valid.poke(true)
      val train = d.io.train.bits
      train.startPc.poke(pc)
      train.cfi.valid.poke(true)
      train.cfi.position.poke(position)
      train.cfi.taken.poke(true)
      train.cfi.attribute.branchType.poke(BranchAttribute.BranchType.Conditional.litValue)
      train.btbMeta(0).valid.poke(true)
      train.btbMeta(0).bits.hit.poke(true)
      train.btbMeta(0).bits.position.poke(position)
      train.btbMeta(0).bits.attribute.branchType.poke(BranchAttribute.BranchType.Conditional.litValue)
      train.tageMeta.provider(0).valid.poke(true)
      train.tageMeta.provider(0).bits.poke(0)
      train.tageMeta.provider_wayMask(0).poke(1 << way)
      train.tageMeta.provider_ctr(0).poke(4)
      train.tageMeta.provider_u(0).poke(u)
      train.tageMeta.alt_differs(0).poke(useful)
    }
    // Capture T0, then remove its valid so committing T1 does not enqueue a
    // duplicate. Continuous-request cases below deliberately keep valid high.
    def latch(): Unit = {
      d.io.train.valid.poke(true)
      d.clock.step()
      d.io.train.valid.poke(false)
      d.probe.trainValid.expect(true.B)
    }
    def update(way: Int, expected: Int, oldU: Option[Int] = None): Unit = {
      latch()
      oldU.foreach(value => d.probe.providerU(0).expect(value))
      d.probe.usefulWrite(way).expect(true.B)
      d.probe.u(way).expect(expected)
      d.clock.step()
      d.probe.trainValid.expect(false.B)
    }
    def waitForClear(row: Int = 1): Unit = {
      d.io.train.valid.poke(false)
      var cycles = 0
      while ((!d.probe.clear.valid.peek().litToBoolean || d.probe.clear.bits.peek().litValue != row) && cycles < 2048) {
        d.clock.step(); cycles += 1
      }
      assert(cycles < 2048, "periodic U clear did not occur")
      d.probe.clear.bits.expect(row)
    }
    def finishClear(): Unit = {
      d.io.train.valid.poke(false)
      var cycles = 0
      while (d.probe.clear.valid.peek().litToBoolean && cycles < 1024) {
        d.clock.step(); cycles += 1
      }
      assert(cycles < 1024, "periodic U clear did not finish")
    }

    resetPredictor()
    setup()
    update(0, 1); update(0, 2); update(0, 3)
    d.probe.providerU(0).expect(3)
    latch()
    d.probe.usefulWrite(0).expect(false.B)
    d.probe.entryWrite(0).expect(false.B)
    d.clock.step()

    resetPredictor()
    setup(); update(0, 1)
    setup(useful = false); latch()
    d.probe.entryWrite(0).expect(true.B)
    d.probe.usefulWrite(0).expect(false.B)
    d.clock.step()
    setup(); update(0, 2); update(0, 3)
    d.io.train.valid.poke(false); d.clock.step(20)
    d.probe.providerU(0).expect(3)

    resetPredictor()
    setup(); update(0, 1)
    setup(way = 1); update(1, 1, Some(0))
    setup(); update(0, 2, Some(1))
    setup(pc = BigInt("80000800", 16)); update(0, 1, Some(0))
    setup(pc = BigInt("80000010", 16)); update(0, 1, Some(0))
    setup(); d.io.train.bits.tageMeta.provider(0).bits.poke(1)
    latch(); d.probe.providerU(0).expect(0); d.clock.step()

    resetPredictor()
    setup()
    d.io.train.bits.btbMeta(0).valid.poke(false)
    d.io.train.bits.tageMeta.provider(0).valid.poke(false)
    d.io.train.bits.cfi.mispredict.poke(true)
    latch()
    val allocatedWay = if (d.probe.allocateWay.peek().litValue == 1) 0 else 1
    d.probe.usefulWrite(allocatedWay).expect(true.B)
    d.probe.u(allocatedWay).expect(0)
    d.clock.step()
    setup(way = allocatedWay, u = 3)
    update(allocatedWay, 1, Some(0))

    resetPredictor()
    setup(position = 3)
    d.io.train.bits.btbMeta(0).bits.position.poke(1)
    d.io.train.bits.tageMeta.provider_ctr(0).poke(3)
    val train = d.io.train.bits
    train.btbMeta(1).valid.poke(true)
    train.btbMeta(1).bits.hit.poke(true)
    train.btbMeta(1).bits.position.poke(3)
    train.btbMeta(1).bits.attribute.branchType.poke(BranchAttribute.BranchType.Conditional.litValue)
    train.tageMeta.provider(1).valid.poke(true)
    train.tageMeta.provider_wayMask(1).poke(2)
    train.tageMeta.provider_ctr(1).poke(4)
    train.tageMeta.alt_differs(1).poke(true)
    latch()
    d.probe.u(0).expect(1); d.probe.u(1).expect(1); d.clock.step()
    d.probe.providerU(0).expect(1); d.probe.providerU(1).expect(1)
    latch()
    d.probe.u(0).expect(2); d.probe.u(1).expect(2); d.clock.step()

    // Prepare T0 on row 0 so T1 and the accepted-write/bypass update happen
    // during row 1's clear, including a simultaneous FIFO shift.
    for (shift <- Seq(false, true)) {
      resetPredictor()
      setup(pc = BigInt("80000002", 16)); update(0, 1); update(0, 2)
      if (shift) {
        waitForClear(0)
        setup(pc = BigInt("80000010", 16), way = 1, useful = false)
        latch()
        d.probe.clear.bits.expect(1)
        d.probe.entryWrite(1).expect(true.B)
      } else {
        waitForClear()
      }
      d.clock.step()
      setup(pc = BigInt("80000002", 16), u = 2); latch()
      d.probe.providerU(0).expect(0)
      d.probe.usefulWrite(0).expect(false.B)
      d.clock.step()
      finishClear()
      setup(pc = BigInt("80000002", 16), u = 2)
      update(0, 1, Some(0))
    }

    resetPredictor()
    setup(pc = BigInt("80000004", 16), position = 3); update(0, 1)
    waitForClear(0)
    setup(pc = BigInt("80000004", 16), position = 3); latch()
    d.probe.u(0).expect(2)
    d.probe.entryWrite(0).expect(true.B)
    d.probe.usefulWrite(0).expect(false.B)
    d.clock.step()
    d.probe.providerU(0).expect(1)
    finishClear()
    setup(pc = BigInt("80000004", 16), position = 3)
    update(0, 1, Some(0))

    resetPredictor()
    setup(pc = BigInt("80000002", 16)); update(0, 1)
    waitForClear(0)
    setup(pc = BigInt("80000002", 16)); latch()
    d.probe.clear.bits.expect(1)
    d.probe.entryWrite(0).expect(true.B)
    d.probe.usefulWrite(0).expect(false.B)
    d.clock.step()
    d.probe.providerU(0).expect(0)
    finishClear()
    setup(pc = BigInt("80000002", 16))
    update(0, 1, Some(0))

    // Consecutive requests must see 4 -> 5 -> 6, including useful 0 -> 1 -> 2.
    resetPredictor()
    setup()
    d.probe.trainValid.expect(false.B)
    d.probe.entryWrite(0).expect(false.B)
    d.clock.step() // A enters T1; B remains on T0.
    d.probe.providerCtr.expect(4); d.probe.newCtr(0).expect(5)
    d.probe.u(0).expect(1)
    d.clock.step() // A commits; B enters T1 and sees A through live bypass.
    d.probe.providerCtr.expect(5); d.probe.newCtr(0).expect(6)
    d.probe.providerU(0).expect(1); d.probe.u(0).expect(2)
    d.io.train.valid.poke(false)
    d.clock.step() // B commits; bubble enters T1.
    d.probe.providerCtr.expect(6); d.probe.providerU(0).expect(2)
    for (_ <- 0 until 3) {
      d.probe.trainValid.expect(false.B)
      d.probe.entryWrite(0).expect(false.B)
      d.probe.usefulWrite(0).expect(false.B)
      d.clock.step()
    }
    d.probe.providerCtr.expect(6); d.probe.providerU(0).expect(2)

    // T1 keys and write data must remain associated with their original
    // PC/history/position/way/outcome while the next T0 request changes.
    resetPredictor()
    setup(useful = false); pokeTrainHistory(d, 3)
    d.clock.step()
    setup(pc = BigInt("80000010", 16), way = 1, useful = false, position = 3)
    pokeTrainHistory(d, 1); d.io.train.bits.cfi.taken.poke(false)
    d.probe.index.expect(3); d.probe.tag(0).expect(4)
    d.probe.newCtr(0).expect(5); d.probe.entryWrite(0).expect(true.B)
    d.probe.entryWrite(1).expect(false.B)
    d.clock.step()
    setup(pc = BigInt("80000020", 16), useful = false, position = 5)
    d.probe.index.expect(9); d.probe.tag(1).expect(0)
    d.probe.newCtr(1).expect(3); d.probe.entryWrite(1).expect(true.B)
    d.probe.entryWrite(0).expect(false.B)
    d.clock.step()
    zeroInputs(d.io)
    d.probe.index.expect(16); d.probe.tag(0).expect(5)
    d.probe.newCtr(0).expect(5); d.probe.entryWrite(0).expect(true.B)
    d.clock.step()
    d.probe.trainValid.expect(false.B)
    d.probe.entryWrite(0).expect(false.B)

    // Reset must discard a request already captured in T1.
    setup(); latch()
    d.reset.poke(true); d.clock.step(2)
    d.io.train.valid.poke(false); d.reset.poke(false)
    d.probe.trainValid.expect(false.B)
    d.clock.step(1024)
    d.probe.entryWrite(0).expect(false.B)
    setup(); update(0, 1, Some(0))

    // Table initialization may reject a valid T1 request; rejected writes
    // must not enter the training bypass.
    zeroInputs(d.io)
    d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
    setup(); latch()
    d.probe.entryWrite(0).expect(false.B)
    d.probe.usefulWrite(0).expect(false.B)
    d.clock.step(1024)
    setup(); update(0, 1, Some(0))
    // Alternate tables and ways for more than two full ring revolutions.
    resetPredictor()
    for (event <- 0 until (bypassEntries * 2 + 3)) {
      setup(pc = BigInt("80000000", 16) + event * 16, way = event % 2, useful = false)
      d.io.train.bits.tageMeta.provider(0).bits.poke(event % d.TageTables)
      latch(); d.clock.step()
      d.probe.nextSlot.expect((event + 1) % bypassEntries)
      d.clock.step(2)
      d.probe.nextSlot.expect((event + 1) % bypassEntries)
    }
    // Saturated no-write requests, like bubbles, must retain all write events.
    val beforeNoWrite = d.probe.nextSlot.peek().litValue
    setup(pc = BigInt("80003000", 16), useful = false)
    d.io.train.bits.tageMeta.provider_ctr(0).poke(7)
    latch(); d.probe.entryWrite(0).expect(false.B); d.clock.step()
    d.probe.nextSlot.expect(beforeNoWrite)

    // Exercise moved qualifiers with independent metadata and bubbles. Distinct
    // tables per BTB slot avoid ambiguous simultaneous updates to one entry.
    resetPredictor()
    val random = new scala.util.Random(0x54414745L)
    for (cycle <- 0 until 512) {
      zeroInputs(d.io)
      d.io.train.valid.poke(random.nextInt(5) != 0)
      val train = d.io.train.bits
      train.startPc.poke(BigInt("80004000", 16) + (cycle % 16) * 16 + random.nextInt(8) * 2)
      train.cfi.valid.poke(random.nextBoolean())
      train.cfi.position.poke(random.nextInt(8))
      train.cfi.taken.poke(random.nextBoolean())
      train.cfi.attribute.branchType.poke(random.nextInt(4))
      for (idx <- train.btbMeta.indices) {
        val btb = train.btbMeta(idx)
        btb.valid.poke(random.nextBoolean())
        btb.bits.hit.poke(random.nextBoolean())
        btb.bits.position.poke(idx * 2)
        btb.bits.attribute.branchType.poke(random.nextInt(4))
        train.tageMeta.provider(idx).valid.poke(random.nextBoolean())
        train.tageMeta.provider(idx).bits.poke((cycle + idx) % d.TageTables)
        train.tageMeta.provider_wayMask(idx).poke(1 << random.nextInt(d.TageNways))
        train.tageMeta.provider_ctr(idx).poke(random.nextInt(8))
        train.tageMeta.provider_u(idx).poke(random.nextInt(4))
        train.tageMeta.alt_differs(idx).poke(random.nextBoolean())
        train.tageMeta.altConf(idx).poke(random.nextBoolean())
      }
      d.clock.step()
    }
    d.io.train.valid.poke(false)
    d.clock.step(2)
    println(s"PASS: TAGE ring ($bypassEntries slots) versus shift-FIFO, T0 qualifiers (512 seeded cycles), T0/T1 latency, consecutive updates, bubbles, request identity, reset, U accumulation/saturation, counter-only writes, ways, allocation, parallel writes, aging and rejected writes")
  }
}
