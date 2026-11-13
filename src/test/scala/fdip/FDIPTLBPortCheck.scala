package boom.fdip.ifu

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import circt.stage.ChiselStage
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.rocket._
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}
import java.nio.file.{Files, Paths}

/** sbt 'boom/Test/runMain boom.fdip.ifu.FDIPTLBPortCheck OUT_DIR' */
object FDIPTLBPortCheck {
  private val base: Parameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8))
  }
  private class AddressWidths(implicit p: Parameters) extends LazyModule {
    val visibility = TLEphemeralNode()
    val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("itlb-test")))))
    val manager = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(
      TLSlaveParameters.v1(address = Seq(AddressSet(0x80000000L, 0x7fffffffL)),
        regionType = RegionType.CACHED, executable = true, supportsGet = TransferSizes(1, 64),
        supportsAcquireB = TransferSizes(64, 64), supportsHint = TransferSizes(1, 64)),
      TLSlaveParameters.v1(address = Seq(AddressSet(0x10000000L, 0xfffffL)),
        regionType = RegionType.UNCACHED, executable = false, supportsGet = TransferSizes(1, 64))
    ), beatBytes = 8, endSinkId = 1)))
    manager := visibility := client
    lazy val module = new LazyModuleImp(this) {}
  }
  private val widths = LazyModule(new AddressWidths()(base))
  private implicit val edge: TLEdgeOut = widths.visibility.edges.out.head
  private def parameters(hypervisor: Boolean): Parameters = base.alterPartial {
    case TileVisibilityNodeKey => widths.visibility
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 8, useHypervisor = hypervisor))
  }

  // Seed cached translations independently of the query under test. Actual
  // demand PTW/refill is exercised separately below, without seeding.
  private class Probe(implicit p: Parameters) extends FDIPTLB(true, 4, TLBConfig(2, 8)) {
    val seed = IO(Input(new Bundle {
      val valid = Bool()
      val duplicate = Bool()
      val virtual = Bool()
      val executable = Bool()
      val cacheable = Bool()
      val guestFault = Bool()
      val gpaValid = Bool()
      val gpaMatchesPrefetch = Bool()
    }))
    when(seed.valid) {
      all_real_entries.foreach(_.invalidate())
      val a = WireInit(0.U.asTypeOf(new TLBEntryData))
      a.ppn := "h80000".U
      a.sx := true.B; a.px := true.B; a.c := true.B; a.hx := true.B
      val b = WireInit(a)
      b.ppn := "h80004".U
      b.sx := seed.executable; b.px := seed.executable
      b.c := seed.cacheable; b.gf := seed.guestFault
      sectored_entries(0)(0).insert("h40000".U, seed.virtual, 0.U, a)
      sectored_entries(1)(0).insert("h40004".U, seed.virtual, 0.U, b)
      when(seed.duplicate) {
        sectored_entries(1)(1).insert("h40004".U, seed.virtual, 0.U, b)
      }
      v_entries_use_stage1 := seed.virtual
      r_gpa_valid := seed.gpaValid
      r_gpa_vpn := Mux(seed.gpaMatchesPrefetch, "h40004".U, "h40000".U)
      r_gpa := "h60004000".U
      r_gpa_is_pte := false.B
    }
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = {
    require(args.length == 1, "provide a fresh output directory")
    val out = Paths.get(args(0)); Files.createDirectories(out)
    for (hypervisor <- Seq(false, true)) {
      implicit val p: Parameters = parameters(hypervisor)
      val rtl = ChiselStage.emitSystemVerilog(new FDIPTLB(true, 4, TLBConfig(2, 8)),
        firtoolOpts = Array("-disable-all-randomization", "-strip-debug-info"))
      Files.writeString(out.resolve(s"ITLB-hypervisor-$hypervisor.sv"), rtl)
      simulate(new Probe) { d =>
        def reset(): Unit = {
          zeroInputs(d.io); zeroInputs(d.seed)
          d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
          d.io.ptw.ptbr.mode.poke(8)
          d.io.ptw.vsatp.mode.poke(8)
          // One TOR rule permits reads/execute in both test PMA regions.
          d.io.ptw.pmp(0).cfg.a.poke(1)
          d.io.ptw.pmp(0).cfg.r.poke(true)
          d.io.ptw.pmp(0).cfg.w.poke(true)
          d.io.ptw.pmp(0).cfg.x.poke(true)
          d.io.ptw.pmp(0).addr.poke(BigInt("90000000", 16) >> 2)
          for (port <- 0 until 2) {
            d.io.req(port).bits.prv.poke(1)
            d.io.req(port).bits.size.poke(1)
            d.io.req(port).bits.cmd.poke(0)
          }
        }
        def addr(port: Int, value: Long): Unit = d.io.req(port).bits.vaddr.poke(value)
        def seed(executable: Boolean = true, cacheable: Boolean = false,
          virtual: Boolean = false, duplicate: Boolean = false, gf: Boolean = false,
          gpaValid: Boolean = false, gpaMatchesPrefetch: Boolean = false): Unit = {
          d.seed.valid.poke(true); d.seed.executable.poke(executable)
          d.seed.cacheable.poke(cacheable); d.seed.virtual.poke(virtual)
          d.seed.duplicate.poke(duplicate); d.seed.guestFault.poke(gf)
          d.seed.gpaValid.poke(gpaValid); d.seed.gpaMatchesPrefetch.poke(gpaMatchesPrefetch)
          d.clock.step(); d.seed.valid.poke(false)
        }
        reset(); seed()
        addr(0, 0x40000000L); addr(1, 0x50000000L)
        d.io.resp(0).miss.expect(false.B); d.io.resp(1).miss.expect(true.B)
        addr(0, 0x50000000L); addr(1, 0x40004000L)
        d.io.resp(0).miss.expect(true.B); d.io.resp(1).miss.expect(false.B)
        d.io.resp(1).paddr.expect(BigInt("80004000", 16))
        d.io.resp(1).cacheable.expect(false.B); d.io.resp(1).prefetchable.expect(false.B)
        addr(0, 0x40000000L)
        d.io.resp(0).cacheable.expect(true.B)
        d.io.resp(1).cacheable.expect(false.B)
        seed(executable = false, cacheable = true)
        d.io.resp(0).pf.inst.expect(false.B); d.io.resp(1).pf.inst.expect(true.B)
        d.io.resp(0).ae.inst.expect(false.B); d.io.resp(1).ae.inst.expect(true.B)
        d.io.resp(1).prefetchable.expect(true.B)

        // An idle demand port cannot hide a prefetch miss or start a PTW.
        addr(1, 0x50000000L); d.io.req(1).valid.poke(true)
        d.clock.step(3); d.io.ptw.req.valid.expect(false.B)
        d.io.resp(1).miss.expect(true.B)
        d.io.req(1).valid.poke(false)
        // Changing port0's address/context cannot change a fixed port1 query.
        seed(); addr(1, 0x40004000L)
        for (pc <- Seq(0x40000000L, 0x50000000L, 0x10000000L); prv <- Seq(0, 1, 3)) {
          addr(0, pc); d.io.req(0).bits.prv.poke(prv)
          d.io.req(0).bits.passthrough.poke(prv == 0)
          d.io.resp(1).miss.expect(false.B)
          d.io.resp(1).paddr.expect(BigInt("80004000", 16))
          d.io.resp(1).cacheable.expect(false.B)
        }

        // Bare/PMA/PMP must also use port1's address and context.
        d.io.req(1).bits.prv.poke(3); addr(1, 0x80001000L); addr(0, 0x10000000L)
        d.io.resp(1).miss.expect(false.B); d.io.resp(1).ae.inst.expect(false.B)
        d.io.resp(1).cacheable.expect(true.B)
        addr(1, 0x10000000L); addr(0, 0x80001000L)
        d.io.resp(1).ae.inst.expect(true.B); d.io.resp(1).cacheable.expect(false.B)
        d.io.req(1).bits.prv.poke(1); d.io.req(1).bits.passthrough.poke(true)
        addr(1, 0x80001000L); d.io.resp(1).paddr.expect(BigInt("80001000", 16))
        d.io.ptw.pmp(0).cfg.x.poke(false); d.io.resp(1).ae.inst.expect(true.B)

        reset(); seed(duplicate = true)
        addr(0, 0x40000000L); addr(1, 0x40004000L)
        d.io.resp(0).miss.expect(false.B); d.io.resp(1).miss.expect(true.B)
        d.io.req(1).valid.poke(true); d.clock.step()
        d.io.req(1).valid.poke(false)
        d.io.resp(0).miss.expect(true.B); d.io.resp(1).miss.expect(true.B)

        reset(); seed(); addr(0, 0x40000000L); addr(1, 0x40004000L)
        d.io.sfence.valid.poke(true); d.clock.step(); d.io.sfence.valid.poke(false)
        d.io.resp(0).miss.expect(true.B); d.io.resp(1).miss.expect(true.B)

        // Actual port0 walk/refill supplies a translation to both query ports.
        for (homogeneous <- Seq(true, false)) {
          reset(); addr(0, 0x40004000L); addr(1, 0x40004000L)
          d.io.req(0).valid.poke(true); d.clock.step(); d.io.req(0).valid.poke(false)
          d.io.ptw.req.valid.expect(true.B)
          d.io.ptw.req.bits.bits.addr.expect(BigInt("40004", 16))
          d.io.req(1).ready.expect(false.B)
          d.io.ptw.req.ready.poke(true); d.clock.step(); d.io.ptw.req.ready.poke(false)
          d.io.ptw.resp.bits.pte.ppn.poke(BigInt("80004", 16))
          d.io.ptw.resp.bits.pte.v.poke(true); d.io.ptw.resp.bits.pte.r.poke(true)
          d.io.ptw.resp.bits.pte.x.poke(true); d.io.ptw.resp.bits.pte.a.poke(true)
          d.io.ptw.resp.bits.level.poke(2); d.io.ptw.resp.bits.homogeneous.poke(homogeneous)
          d.io.ptw.resp.valid.poke(true)
          d.io.resp(1).miss.expect(true.B)
          d.clock.step(); d.io.ptw.resp.valid.poke(false)
          d.io.resp(0).miss.expect(false.B); d.io.resp(1).miss.expect(false.B)
          d.io.resp(1).paddr.expect(BigInt("80004000", 16))
          addr(0, 0x10000000L)
          d.io.resp(1).ae.inst.expect(false.B); d.io.resp(1).cacheable.expect(true.B)
          d.io.resp(1).prefetchable.expect(homogeneous.B)
        }

        if (hypervisor) {
          reset(); seed(virtual = true)
          d.io.req(1).bits.v.poke(true); addr(1, 0x40004000L)
          addr(0, 0x50000000L)
          d.io.resp(1).miss.expect(false.B); d.io.resp(1).gf.inst.expect(false.B)
          // GPA identity belongs to the prefetch VPN, never the demand VPN.
          seed(virtual = true, gf = true)
          d.io.resp(1).miss.expect(true.B)
          d.io.resp(1).gf.inst.expect(true.B)
          addr(0, 0x40000000L)
          seed(virtual = true, gf = true, gpaValid = true)
          d.io.resp(1).miss.expect(true.B)
          seed(virtual = true, gf = true, gpaValid = true, gpaMatchesPrefetch = true)
          d.io.resp(1).miss.expect(false.B)
          d.io.resp(1).gf.inst.expect(true.B)
          d.io.resp(1).gpa.expect(BigInt("60004000", 16))
          d.io.req(1).bits.v.poke(false)
          d.io.resp(1).miss.expect(true.B)
        }
        println(s"PASS: FDIPTLB independent port queries (hypervisor=$hypervisor), multi-set hit/miss, " +
          "permissions/attributes, PMA/PMP/bare, duplicate recovery, sfence and demand-only PTW/refill")
      }
    }
  }
}
