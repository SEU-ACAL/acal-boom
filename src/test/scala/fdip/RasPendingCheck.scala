package boom.fdip.ifu.bpd.ras

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import boom.fdip.ifu.bpd.BoomBpdParams
import scala.collection.mutable

/** Run with: sbt 'boom/Test/runMain boom.fdip.ifu.bpd.ras.RasPendingCheck'. */
object RasPendingCheck {
  private val baseParameters: Parameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 4,
      bpd = BoomBpdParams(ras = BoomRasParams())))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(
      TLMasterParameters.v1("ras-pending-test")))))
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
  private case class Snapshot(ssp: BigInt, sctr: BigInt, rFlag: Boolean, r: BigInt,
    wFlag: Boolean, w: BigInt, nFlag: Boolean, n: BigInt, top: BigInt)
  private case class Event(tick: Int, action: Int, pc: Int, meta: Snapshot)

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = {
    var checks = 0
    var failures = 0
    var cases = 0
    var failedCases = 0
    var label = "initialization"
    val firstFailures = mutable.ArrayBuffer.empty[String]
    simulate(new BoomRAS) { d =>
      def snapshot(): Snapshot = {
        val m = d.io.meta
        Snapshot(m.ssp.peek().litValue, m.sctr.peek().litValue,
          m.tosr.flag.peek().litToBoolean, m.tosr.value.peek().litValue,
          m.tosw.flag.peek().litToBoolean, m.tosw.value.peek().litValue,
          m.nos.flag.peek().litToBoolean, m.nos.value.peek().litValue,
          d.io.topRetAddr.peek().litValue)
      }
      def check(ok: Boolean, message: => String): Unit = {
        checks += 1
        if (!ok) {
          failures += 1
          if (firstFailures.size < 24) firstFailures += s"$label: $message"
        }
      }
      def expectTop(addr: BigInt, context: String): Unit = {
        val actual = d.io.topRetAddr.peek().litValue
        check(actual == addr, s"$context: top=0x${actual.toString(16)}, expected=0x${addr.toString(16)}")
      }
      def clearValids(): Unit = {
        d.io.specIn.valid.poke(false)
        d.io.commit.valid.poke(false)
        d.io.redirect.valid.poke(false)
      }
      def idle(cycles: Int = 1): Unit = {
        clearValids()
        d.clock.step(cycles)
      }
      def driveSpec(action: Int, pc: Int): Unit = {
        d.io.specIn.valid.poke(true)
        d.io.specIn.bits.attribute.rasAction.poke(action)
        d.io.specIn.bits.attribute.branchType.poke(if (action == 1) 3 else if (action == 2) 2 else 0)
        d.io.specIn.bits.startPc.poke(pc)
        d.io.specIn.bits.cfiPosition.poke(1)
      }
      def predict(action: Int, pc: Int = 0): Snapshot = {
        val before = snapshot()
        driveSpec(action, pc)
        d.clock.step()
        clearValids()
        if (action == 2) {
          val after = snapshot()
          check(after.rFlag == before.wFlag && after.r == before.w,
            s"push did not allocate previous tosw: before=$before after=$after")
          check(after.nFlag == before.rFlag && after.n == before.r,
            s"pending nos does not point to previous top: before=$before after=$after")
        }
        before
      }
      def driveCommit(e: Event): Unit = {
        d.io.commit.valid.poke(true)
        d.io.commit.bits.cfiValid.poke(e.action != 0)
        d.io.commit.bits.taken.poke(true)
        d.io.commit.bits.attribute.rasAction.poke(e.action)
        d.io.commit.bits.startPc.poke(e.pc)
        d.io.commit.bits.cfiPosition.poke(1)
        d.io.commit.bits.meta.ssp.poke(e.meta.ssp)
        d.io.commit.bits.meta.tosw.flag.poke(e.meta.wFlag)
        d.io.commit.bits.meta.tosw.value.poke(e.meta.w)
      }
      def redirect(s: Snapshot, action: Int, pc: Int = 0): Unit = {
        clearValids()
        val m = d.io.redirect.bits.rasMeta
        m.ssp.poke(s.ssp); m.sctr.poke(s.sctr)
        m.tosr.flag.poke(s.rFlag); m.tosr.value.poke(s.r)
        m.tosw.flag.poke(s.wFlag); m.tosw.value.poke(s.w)
        m.nos.flag.poke(s.nFlag); m.nos.value.poke(s.n)
        m.topRetAddr.poke(s.top)
        d.io.redirect.valid.poke(true)
        d.io.redirect.bits.cfiValid.poke(true)
        d.io.redirect.bits.taken.poke(true)
        d.io.redirect.bits.attribute.rasAction.poke(action)
        d.io.redirect.bits.startPc.poke(pc)
        d.io.redirect.bits.cfiPosition.poke(1)
        d.clock.step()
        clearValids()
      }
      def runCase(name: String)(body: => Unit): Unit = {
        label = name
        cases += 1
        val before = failures
        zeroInputs(d.io)
        d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
        idle()
        expectTop(0, "reset")
        body
        val count = failures - before
        if (count != 0) failedCases += 1
        println(s"RAS_PENDING_CASE $name ${if (count == 0) "PASS" else s"FAIL failures=$count"}")
      }
      def expectLogical(stack: Seq[BigInt], context: String): Unit = {
        expectTop(stack.lastOption.getOrElse(BigInt(0)), context)
        var frames = 0
        var ctr = 0
        var prev: Option[BigInt] = None
        stack.foreach { addr =>
          if (prev.contains(addr) && ctr < 7) ctr += 1
          else { frames += 1; ctr = 0 }
          prev = Some(addr)
        }
        val m = snapshot()
        check(m.sctr == ctr, s"$context: sctr=${m.sctr}, expected=$ctr")
        check(m.ssp == frames % 16, s"$context: ssp=${m.ssp}, expected=${frames % 16}")
      }

      runCase("push_idle_pop") {
        predict(2, 0x1000); expectTop(0x1004, "immediate push")
        idle(3); expectTop(0x1004, "pending drained during idle")
        predict(1); expectTop(0, "pop")
      }
      runCase("consecutive_distinct_push_pop") {
        val stack = mutable.ArrayBuffer.empty[BigInt]
        for (i <- 0 until 6) {
          predict(2, 0x1000 + i * 0x10)
          stack += BigInt(0x1004 + i * 0x10)
          expectLogical(stack.toSeq, s"push $i")
        }
        while (stack.nonEmpty) {
          predict(1); stack.remove(stack.size - 1)
          expectLogical(stack.toSeq, "consecutive pop")
        }
      }
      runCase("recursion_and_counter_saturation") {
        val stack = mutable.ArrayBuffer.empty[BigInt]
        for (i <- 0 until 12) {
          predict(2, 0x2000); stack += BigInt(0x2004)
          expectLogical(stack.toSeq, s"recursive push $i")
        }
        while (stack.nonEmpty) {
          predict(1); stack.remove(stack.size - 1)
          expectLogical(stack.toSeq, "recursive pop")
        }
      }
      runCase("nos_after_idle_then_push") {
        predict(2, 0x1000); predict(2, 0x2000); idle(3)
        predict(2, 0x3000); expectTop(0x3004, "push after gap")
        for (addr <- Seq(0x2004, 0x1004, 0)) {
          predict(1); expectTop(addr, "pop after gap")
        }
      }
      runCase("ordinary_redirect_and_slot_reuse") {
        predict(2, 0x1000); idle(2)
        val saved = snapshot()
        predict(2, 0x2000); idle(2)
        redirect(saved, 0); expectTop(0x1004, "restore")
        predict(2, 0x3000); expectTop(0x3004, "reuse restored tosw")
        predict(1); expectTop(0x1004, "return from reused slot")
      }
      runCase("redirect_call_then_immediate_return") {
        predict(2, 0x1000); idle(2)
        val saved = snapshot()
        predict(2, 0x2000); idle(2)
        redirect(saved, 2, 0x3000); expectTop(0x3004, "redirect call")
        predict(1); expectTop(0x1004, "immediate return after recovery call")
      }
      runCase("redirect_return_from_mature_checkpoint") {
        predict(2, 0x1000); predict(2, 0x2000); idle(2)
        val saved = snapshot()
        predict(2, 0x3000); idle(2)
        redirect(saved, 1); expectTop(0x1004, "redirect return")
        predict(1); expectTop(0, "remaining return")
      }
      runCase("pending_wrong_path_write_with_redirect") {
        predict(2, 0x1000); idle(2)
        val saved = snapshot()
        predict(2, 0x2000)
        redirect(saved, 0); expectTop(0x1004, "restore while old pending drains")
        predict(2, 0x3000); expectTop(0x3004, "overwrite wrong-path slot")
        predict(1); expectTop(0x1004, "return from corrected slot")
      }
      for ((name, commitOffset) <- Seq(
        "commit_pop_before_spec_pop" -> -1,
        "commit_pop_counter_forwarding" -> 0,
        "commit_pop_after_spec_pop" -> 1)) {
        runCase(name) {
          val first = predict(2, 0x1000)
          val second = predict(2, 0x1000)
          val recursiveReturn = predict(1)
          predict(2, 0x2000)
          driveCommit(Event(0, 2, 0x1000, first)); d.clock.step(); clearValids()
          driveCommit(Event(1, 2, 0x1000, second)); d.clock.step(); clearValids()
          val committedReturn = Event(2, 1, 0, recursiveReturn)
          // Sweep retirement around the speculative return to distinguish
          // same-edge forwarding from reclaiming a still-needed old version.
          if (commitOffset < 0) {
            driveCommit(committedReturn); d.clock.step(); clearValids()
          }
          if (commitOffset == 0) driveCommit(committedReturn)
          driveSpec(1, 0); d.clock.step(); clearValids()
          expectLogical(Seq(BigInt(0x1004)), s"speculative return, commitOffset=$commitOffset")
          if (commitOffset > 0) {
            driveCommit(committedReturn); d.clock.step(); clearValids()
            expectLogical(Seq(BigInt(0x1004)), "retirement after speculative return")
          }
          predict(1); expectLogical(Seq.empty, "return after reclaimed recursive version")
        }
      }
      runCase("underflow_cache_consistency") {
        predict(2, 0x1000); idle(3)
        predict(1); expectTop(0, "balanced return")
        predict(1)
        // All committed entries are reset to zero; the invalid speculative
        // pointer must select that fallback rather than a retained call.
        expectTop(0, s"underflow fallback, meta=${snapshot()}")
        idle(); expectTop(0, "idle after underflow")
      }
      runCase("random_balanced_without_retirement") {
        val random = new scala.util.Random(0x524153L)
        for (epoch <- 0 until 200) {
          zeroInputs(d.io)
          d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
          idle()
          val stack = mutable.ArrayBuffer.empty[BigInt]
          for (tick <- 0 until 40) {
            val choice = random.nextInt(100)
            val action = if (choice < 35 && stack.size < 6) 2
              else if (choice < 65 && stack.nonEmpty) 1 else 0
            val pc = 0x1000 + random.nextInt(4) * 0x10
            predict(action, pc)
            if (action == 2) stack += BigInt(pc + 4)
            else if (action == 1) stack.remove(stack.size - 1)
            expectLogical(stack.toSeq, s"epoch=$epoch tick=$tick action=$action")
          }
        }
        println("RAS_PENDING_RANDOM_NO_RETIRE epochs=200 cyclesPerEpoch=40 seed=0x524153")
      }
      runCase("random_unique_addresses_with_retirement_and_wrap") {
        val random = new scala.util.Random(0x524153L)
        val stack = mutable.ArrayBuffer.empty[BigInt]
        val retirement = mutable.Queue.empty[Event]
        for (tick <- 0 until 5000) {
          val choice = random.nextInt(100)
          val action = if (choice < 35 && stack.size < 6) 2
            else if (choice < 65 && stack.nonEmpty) 1 else 0
          val pc = 0x1000 + tick * 8
          val before = snapshot()
          check(!d.io.specNearOverflow.peek().litToBoolean, s"tick=$tick: unexpected queue pressure")
          if (retirement.headOption.exists(_.tick + 6 <= tick)) driveCommit(retirement.dequeue())
          driveSpec(action, pc); d.clock.step(); clearValids()
          retirement.enqueue(Event(tick, action, pc, before))
          if (action == 2) stack += BigInt(pc + 4)
          else if (action == 1) stack.remove(stack.size - 1)
          expectLogical(stack.toSeq, s"unique tick=$tick action=$action")
        }
        while (retirement.nonEmpty) {
          driveCommit(retirement.dequeue()); d.clock.step(); clearValids()
          expectLogical(stack.toSeq, "unique retirement drain")
        }
        idle(2); expectLogical(stack.toSeq, "unique final idle")
        println("RAS_PENDING_RANDOM_UNIQUE cycles=5000 seed=0x524153")
      }
      runCase("random_balanced_with_retirement_and_wrap") {
        val random = new scala.util.Random(0x524153L)
        val stack = mutable.ArrayBuffer.empty[BigInt]
        val retirement = mutable.Queue.empty[Event]
        val history = mutable.Queue.empty[String]
        var printedFirstFailure = false
        var pushes = 0
        var pops = 0
        for (tick <- 0 until 10000) {
          val failuresBeforeTick = failures
          val choice = random.nextInt(100)
          val action = if (choice < 35 && stack.size < 6) 2
            else if (choice < 65 && stack.nonEmpty) 1 else 0
          val pc = 0x1000 + random.nextInt(4) * 0x10
          val before = snapshot()
          check(!d.io.specNearOverflow.peek().litToBoolean, s"tick=$tick: unexpected queue pressure")
          val retiring = if (retirement.headOption.exists(_.tick + 6 <= tick))
            Some(retirement.dequeue()) else None
          retiring.foreach(driveCommit)
          driveSpec(action, pc)
          d.clock.step(); clearValids()
          retirement.enqueue(Event(tick, action, pc, before))
          if (action == 2) {
            pushes += 1; stack += BigInt(pc + 4)
            val after = snapshot()
            check(after.nFlag == before.rFlag && after.n == before.r,
              s"tick=$tick: predecessor changed across pending push: before=$before after=$after")
          } else if (action == 1) {
            pops += 1; stack.remove(stack.size - 1)
          }
          expectLogical(stack.toSeq, s"tick=$tick action=$action")
          history.enqueue(s"tick=$tick action=$action pc=0x${pc.toHexString} " +
            s"before=$before after=${snapshot()} retire=$retiring " +
            s"logical=${stack.map(a => "0x" + a.toString(16)).mkString("[", ",", "]")}")
          if (history.size > 24) history.dequeue()
          if (!printedFirstFailure && failures != failuresBeforeTick) {
            printedFirstFailure = true
            history.foreach(line => println(s"RAS_PENDING_FIRST_FAILURE_TRACE $line"))
          }
        }
        while (retirement.nonEmpty) {
          driveCommit(retirement.dequeue()); d.clock.step(); clearValids()
          expectLogical(stack.toSeq, "retirement drain")
        }
        idle(2); expectLogical(stack.toSeq, "final idle")
        println(s"RAS_PENDING_RANDOM cycles=10000 seed=0x524153 pushes=$pushes pops=$pops")
      }
    }
    println(s"RAS_PENDING_SUMMARY cases=$cases failedCases=$failedCases checks=$checks failures=$failures")
    firstFailures.foreach(message => println(s"RAS_PENDING_FAILURE $message"))
    require(failures == 0, s"RAS pending-write regression failed: $failures checks in $failedCases cases")
  }
}
