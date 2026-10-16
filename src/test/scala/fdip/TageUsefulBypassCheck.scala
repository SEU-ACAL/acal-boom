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

/** Run with: sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TageUsefulBypassCheck'. */
object TageUsefulBypassCheck {
  private val baseParameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8,
      globalHistoryLength = 119))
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

  private class Probe extends TageBranchPredictor {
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
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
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
    setup(useful = false); d.io.train.bits.phr.poke(3)
    d.clock.step()
    setup(pc = BigInt("80000010", 16), way = 1, useful = false, position = 3)
    d.io.train.bits.phr.poke(1); d.io.train.bits.cfi.taken.poke(false)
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
    println("PASS: TAGE T0/T1 latency, consecutive updates, bubbles, request identity, reset, U accumulation/saturation, counter-only writes, ways, allocation, parallel writes, aging and rejected writes")
  }
}
