package boom.fdip.ifu

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import circt.stage.ChiselStage
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.rocket.ICacheParams
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import java.nio.file.{Files, Paths}

/** sbt 'boom/Test/runMain boom.fdip.ifu.PrefetchTranslationRegisterCheck OUT_DIR' */
object PrefetchTranslationRegisterCheck {
  private val ways = 8
  private val base: Parameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8),
      icache = Some(ICacheParams(nSets = 64, nWays = ways, fetchBytes = 16, blockBytes = 64)))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("prefetch-test")))))
    val manager = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(
      TLSlaveParameters.v1(address = Seq(AddressSet(0, BigInt("ffffffff", 16))),
        supportsGet = TransferSizes(1, 64))), beatBytes = 8)))
    manager := visibility := client
    lazy val module = new LazyModuleImp(this) {}
  }
  private val widths = LazyModule(new AddressWidths()(base))
  private val parameters: Parameters = base.alterPartial {
    case TileVisibilityNodeKey => widths.visibility
  }
  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = {
    implicit val p: Parameters = parameters
    require(args.length == 1, "provide a fresh output directory")
    val out = Paths.get(args(0)); Files.createDirectories(out)
    Files.writeString(out.resolve("PrefetchPipe.sv"),
      ChiselStage.emitSystemVerilog(new PrefetchPipe,
        firtoolOpts = Array("-disable-all-randomization", "-strip-debug-info",
          "-lowering-options=disallowLocalVariables")))
    simulate(new PrefetchPipe) { d =>
      val empty = Vector.fill[Option[BigInt]](ways)(None)
      val memory = scala.collection.mutable.Map.empty[Int, Vector[Option[BigInt]]]
      val enqueues = scala.collection.mutable.ArrayBuffer.empty[(BigInt, BigInt)]
      val misses = scala.collection.mutable.ArrayBuffer.empty[BigInt]
      def set(pc: BigInt): Int = ((pc >> 6) & 63).toInt
      def tag(pc: BigInt): BigInt = pc >> 12
      def metadata(values: Vector[Option[BigInt]]): Unit = {
        for (w <- 0 until ways) {
          d.io.metaRead.resp(w).valid.poke(values(w).isDefined)
          d.io.metaRead.resp(w).bits.pTag.poke(values(w).getOrElse(BigInt(0)))
        }
      }
      // A read snapshots metadata before a simultaneous refill write, so the
      // test exercises both live and saved refill correction of stale SRAM data.
      def tick(): Unit = {
        val read = d.io.metaRead.req.valid.peek().litToBoolean &&
          d.io.metaRead.req.ready.peek().litToBoolean
        val snapshot = if (read)
          memory.getOrElse(d.io.metaRead.req.bits.vSetIdx.peek().litValue.toInt, empty)
        else empty
        if (d.io.wayLookupWrite.valid.peek().litToBoolean &&
          d.io.wayLookupWrite.ready.peek().litToBoolean) {
          enqueues += ((d.io.wayLookupWrite.bits.entry.pTag.peek().litValue,
            d.io.wayLookupWrite.bits.entry.waymask.peek().litValue))
        }
        if (d.io.missReq.valid.peek().litToBoolean && d.io.missReq.ready.peek().litToBoolean)
          misses += d.io.missReq.bits.blkPaddr.peek().litValue
        if (d.io.missResp.valid.peek().litToBoolean) {
          val index = d.io.missResp.bits.vSetIdx.peek().litValue.toInt
          val w = d.io.missResp.bits.way.peek().litValue.toInt
          val t = d.io.missResp.bits.blkPaddr.peek().litValue >> 6
          memory(index) = memory.getOrElse(index, empty).updated(w, Some(t))
        }
        d.clock.step()
        metadata(snapshot)
      }
      def reset(): Unit = {
        zeroInputs(d.io); memory.clear(); enqueues.clear(); misses.clear()
        d.io.tlbReq.ready.poke(true); d.io.metaRead.req.ready.poke(true)
        d.io.wayLookupWrite.ready.poke(true); d.io.missReq.ready.poke(true)
        d.io.tlbResp.prefetchable.poke(true)
        d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
      }
      def seed(pc: BigInt, w: Int): Unit =
        memory(set(pc)) = memory.getOrElse(set(pc), empty).updated(w, Some(tag(pc)))
      def refill(pc: BigInt, w: Int): Unit = {
        d.io.missResp.valid.poke(true)
        d.io.missResp.bits.vSetIdx.poke(set(pc))
        d.io.missResp.bits.blkPaddr.poke(pc >> 6)
        d.io.missResp.bits.way.poke(w)
      }
      def accept(va: BigInt, pa: BigInt, miss: Boolean = false): Unit = {
        d.io.fromFtq.valid.poke(true); d.io.fromFtq.bits.fetch_pc.poke(va)
        d.io.tlbResp.paddr.poke(pa); d.io.tlbResp.miss.poke(miss)
        d.io.fromFtq.ready.expect(true.B)
        d.io.tlbReq.bits.vaddr.expect(va)
        tick(); d.io.fromFtq.valid.poke(false)
      }
      def expectWay(pa: BigInt, mask: BigInt, fault: Boolean = false): Unit = {
        d.io.wayLookupWrite.valid.expect(true.B)
        d.io.wayLookupWrite.bits.entry.pTag.expect(tag(pa))
        d.io.wayLookupWrite.bits.entry.vSetIdx.expect(set(pa))
        d.io.wayLookupWrite.bits.entry.waymask.expect(mask)
        d.io.wayLookupWrite.bits.entry.fetchFault.expect(fault.B)
      }
      def enterReplay(va: BigInt, pa: BigInt): Unit = {
        accept(va, pa, miss = true)
        d.io.wayLookupWrite.valid.expect(false.B)
        tick() // Idle -> ItlbResend; ignore initial metadata without a translation.
        d.io.tlbReq.valid.expect(true.B)
        d.io.tlbReq.bits.vaddr.expect(va)
        d.io.fromFtq.ready.expect(false.B)
      }
      val va = BigInt("40000000", 16)
      val pa = BigInt("80000000", 16)

      // Sustain one initial lookup per cycle while the live response belongs
      // to a different S0 transaction. Output must retain the retiring pTag.
      reset(); seed(pa, 5); seed(pa + 64, 3)
      accept(va, pa)
      for ((livePa, liveMiss) <- Seq((pa + 0x10000, true), (pa + 0x20000, false))) {
        d.io.tlbResp.paddr.poke(livePa); d.io.tlbResp.miss.poke(liveMiss)
        expectWay(pa, BigInt(1) << 5)
      }
      accept(va + 64, pa + 64)
      expectWay(pa + 64, BigInt(1) << 3); tick(); tick()
      assert(enqueues.toSeq == Seq((tag(pa), BigInt(1) << 5),
        (tag(pa + 64), BigInt(1) << 3)))
      assert(misses.isEmpty)

      // Replay-hit-cycle refills must survive until the fresh metadata
      // response: allocate, replace the old matching way, or replace another way.
      for (kind <- 0 until 3) {
        reset()
        if (kind != 0) seed(pa, 5)
        enterReplay(va, pa)
        val refillPa = if (kind == 0) pa else pa + 0x1000
        val refillWay = if (kind == 2) 2 else 5
        refill(refillPa, refillWay)
        d.io.tlbResp.paddr.poke(pa); d.io.tlbResp.miss.poke(false)
        d.io.wayLookupWrite.valid.expect(false.B)
        d.io.wayLookupWrite.bits.entry.pTag.expect(0)
        d.io.wayLookupWrite.bits.entry.waymask.expect(0)
        d.io.metaRead.req.valid.expect(true.B)
        tick(); d.io.missResp.valid.poke(false)
        val mask = if (kind == 1) BigInt(0) else BigInt(1) << 5
        // Metadata reflects the pre-refill snapshot. Changing the live
        // response now cannot change the captured replay translation.
        d.io.tlbResp.paddr.poke(pa + 0x3000); d.io.tlbResp.miss.poke(true)
        expectWay(pa, mask); tick(); tick(); tick()
        assert(enqueues.toSeq == Seq((tag(pa), mask)))
        assert(misses.toSeq == (if (kind == 1) Seq(pa >> 6) else Seq.empty))
      }

      // A new refill in the metadata-response cycle overrides the saved one.
      reset(); enterReplay(va, pa)
      refill(pa, 5); d.io.tlbResp.paddr.poke(pa); d.io.tlbResp.miss.poke(false)
      tick(); refill(pa + 0x1000, 5)
      expectWay(pa, 0); tick(); d.io.missResp.valid.poke(false); tick(); tick()
      assert(misses.toSeq == Seq(pa >> 6))

      // TLB backpressure cannot complete a replay. Metadata backpressure after
      // the hit delays only its reread; WayLookup backpressure retains the result.
      reset(); enterReplay(va, pa)
      d.io.tlbReq.ready.poke(false); d.io.tlbResp.miss.poke(false)
      for (_ <- 0 until 2) { tick(); d.io.wayLookupWrite.valid.expect(false.B) }
      d.io.tlbReq.ready.poke(true); d.io.tlbResp.paddr.poke(pa)
      d.io.metaRead.req.ready.poke(false); refill(pa, 7)
      tick(); d.io.missResp.valid.poke(false)
      d.io.tlbResp.paddr.poke(pa + 0x1000); d.io.tlbResp.miss.poke(true)
      for (_ <- 0 until 3) {
        d.io.metaRead.req.valid.expect(true.B)
        d.io.metaRead.req.bits.vSetIdx.expect(set(pa))
        d.io.wayLookupWrite.valid.expect(false.B); tick()
      }
      d.io.metaRead.req.ready.poke(true); d.io.wayLookupWrite.ready.poke(false)
      tick(); expectWay(pa, BigInt(1) << 7)
      for (_ <- 0 until 3) { tick(); expectWay(pa, BigInt(1) << 7) }
      refill(pa + 0x1000, 7); expectWay(pa, 0)
      tick(); d.io.missResp.valid.poke(false); expectWay(pa, 0)
      refill(pa, 1); expectWay(pa, 2)
      tick(); d.io.missResp.valid.poke(false); expectWay(pa, 2)
      d.io.wayLookupWrite.ready.poke(true); tick(); tick()
      assert(enqueues.toSeq == Seq((tag(pa), BigInt(2))))
      assert(misses.isEmpty)

      // Both initial and replay faults / non-prefetchable translations are
      // sampled with their pTag. Later live responses must not alter S1/S2.
      for (replay <- Seq(false, true); fault <- 0 to 3) {
        reset()
        if (replay) enterReplay(va, pa)
        d.io.tlbResp.ae.inst.poke(fault == 1)
        d.io.tlbResp.pf.inst.poke(fault == 2)
        d.io.tlbResp.gf.inst.poke(fault == 3)
        d.io.tlbResp.prefetchable.poke(false)
        if (replay) {
          d.io.tlbResp.miss.poke(false); d.io.tlbResp.paddr.poke(pa); tick()
        } else accept(va, pa)
        d.io.tlbResp.ae.inst.poke(false); d.io.tlbResp.pf.inst.poke(false)
        d.io.tlbResp.gf.inst.poke(false); d.io.tlbResp.prefetchable.poke(true)
        d.io.tlbResp.paddr.poke(pa + 0x1000)
        expectWay(pa, 0, fault != 0); tick(); tick(); tick()
        assert(enqueues.size == 1 && misses.isEmpty)
      }

      // Once WayLookup accepted B while S2 still holds A, EnterS2 must not
      // enqueue B twice or capture a new live translation into its miss request.
      reset(); d.io.missReq.ready.poke(false)
      accept(va, pa); accept(va + 64, pa + 64)
      expectWay(pa + 64, 0); tick()
      d.io.tlbResp.paddr.poke(pa + 0x1000)
      for (_ <- 0 until 3) {
        d.io.wayLookupWrite.valid.expect(false.B)
        d.io.fromFtq.ready.expect(false.B)
        d.io.missReq.bits.blkPaddr.expect(pa >> 6); tick()
      }
      d.io.missReq.ready.poke(true); tick()
      d.io.missReq.valid.expect(true.B)
      d.io.missReq.bits.blkPaddr.expect((pa + 64) >> 6); tick()
      assert(enqueues.size == 2 && misses.toSeq == Seq(pa >> 6, (pa + 64) >> 6))

      // Flush wins over a replay hit/refill, and over a held enqueue. Neither
      // saved translation nor refill validity may leak into the next request.
      for (afterHit <- Seq(false, true)) {
        reset(); enterReplay(va, pa)
        d.io.tlbResp.miss.poke(false); d.io.tlbResp.paddr.poke(pa); refill(pa, 5)
        d.io.wayLookupWrite.ready.poke(false)
        if (afterHit) { tick(); expectWay(pa, BigInt(1) << 5) }
        d.io.flush.poke(true)
        d.io.wayLookupWrite.valid.expect(false.B); d.io.fromFtq.ready.expect(false.B)
        tick(); d.io.flush.poke(false); d.io.missResp.valid.poke(false)
        memory.clear(); d.io.wayLookupWrite.ready.poke(true)
        accept(va, pa); expectWay(pa, 0); tick(); tick(); tick()
        assert(enqueues.toSeq == Seq((tag(pa), BigInt(0))))
        assert(misses.toSeq == Seq(pa >> 6))
      }
      println("PASS: registered initial/replay translation, stale-metadata refill capture, " +
        "replacement, live-refill priority, TLB/meta/WayLookup/S2 backpressure, faults, " +
        "non-prefetchable requests, back-to-back acceptance and flush")
    }
  }
}
