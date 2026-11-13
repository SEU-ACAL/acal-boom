package boom.fdip.ifu

import chisel3._
import chisel3.reflect.DataMirror
import chisel3.simulator.EphemeralSimulator._
import chisel3.util.Decoupled
import circt.stage.ChiselStage
import java.nio.file.{Files, Paths}
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tile.{TileKey, TileVisibilityNodeKey}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import boom.fdip.common.{BoomCoreParams, BoomTileParams}

/** Run with: sbt 'boom/Test/runMain boom.fdip.ifu.FetchBufferDebugCheck OUT_DIR'. */
object FetchBufferDebugCheck {
  private val base: Parameters = Parameters.empty.alterPartial {
    case TileKey => BoomTileParams(core = BoomCoreParams(fetchWidth = 4, decodeWidth = 2))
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
  private def parameters(enabled: Boolean): Parameters = base.alterPartial {
    case TileVisibilityNodeKey => widths.visibility
    case TileKey => base(TileKey).asInstanceOf[BoomTileParams].copy(
      core = base(TileKey).asInstanceOf[BoomTileParams].core.copy(enableFetchBufferDebug = enabled))
  }
  private implicit val p: Parameters = parameters(true)

  private class ComparisonHarness extends Module {
    val io = IO(new Bundle {
      val enq = Flipped(Decoupled(new FetchBundle))
      val ready = Input(Bool())
      val clear = Input(Bool())
      val valid = Output(Bool())
      val debugPc = Output(UInt(40.W))
      val debugInst = Output(UInt(32.W))
    })
    val on = Module(new FetchBuffer()(parameters(true)))
    val off = Module(new FetchBuffer()(parameters(false)))
    for (m <- Seq(on, off)) {
      m.io.enq.valid := io.enq.valid
      m.io.enq.bits := io.enq.bits
      m.io.deq.ready := io.ready
      m.io.clear := io.clear
    }
    io.enq.ready := on.io.enq.ready
    io.valid := on.io.deq.valid
    io.debugPc := on.io.deq.bits.uops(0).bits.debug_pc
    io.debugInst := on.io.deq.bits.uops(0).bits.debug_inst
    assert(on.io.enq.ready === off.io.enq.ready)
    assert(on.io.deq.valid === off.io.deq.valid)
    val fields = Seq("inst", "pc_lob", "ftq_idx", "edge_inst", "is_rvc", "is_sfb",
      "taken", "xcpt_pf_if", "xcpt_ae_if", "bp_debug_if", "bp_xcpt_if")
    for ((a, b) <- on.io.deq.bits.uops.zip(off.io.deq.bits.uops)) {
      assert(a.valid === b.valid)
      when (on.io.deq.valid && a.valid && !io.clear) {
        for (field <- fields) {
          assert(a.bits.elements(field).asUInt === b.bits.elements(field).asUInt)
        }
        assert(b.bits.debug_pc === 0.U)
        assert(b.bits.debug_inst === 0.U)
      }
    }
  }

  private def zeroInputs(data: Data): Unit = data match {
    case r: Record => r.elements.values.foreach(zeroInputs)
    case v: Vec[_] => v.foreach(zeroInputs)
    case leaf if DataMirror.directionOf(leaf) == ActualDirection.Input => leaf.poke(BigInt(0))
    case _ => ()
  }

  def main(args: Array[String]): Unit = {
    require(args.length == 1, "Specify a fresh output directory")
    val out = Paths.get(args(0))
    Files.createDirectories(out)
    for (enabled <- Seq(true, false)) {
      val rtl = ChiselStage.emitSystemVerilog(new FetchBuffer()(parameters(enabled)),
        firtoolOpts = Array("-disable-all-randomization", "-strip-debug-info"))
      val registers = "(?m)^\\s*reg\\b[^;\\n]*\\bfb_uop_ram_\\d+_debug_(?:pc|inst)\\b".r
      require(registers.findFirstIn(rtl).nonEmpty == enabled,
        s"Unexpected debug storage with enableFetchBufferDebug=$enabled")
      Files.writeString(out.resolve(if (enabled) "FetchBuffer-debug-on.sv" else "FetchBuffer-debug-off.sv"), rtl)
    }
    simulate(new ComparisonHarness) { d =>
      zeroInputs(d.io)
      d.reset.poke(true); d.clock.step(2); d.reset.poke(false)
      d.io.enq.valid.poke(true)
      d.io.enq.bits.pc.poke(0x80001000L)
      d.io.enq.bits.mask.poke(1)
      d.io.enq.bits.raw_mask.poke(1)
      d.io.enq.bits.edge_inst.poke(true)
      d.io.enq.bits.insts(0).poke(0x12345013)
      d.io.enq.bits.exp_insts(0).poke(0x12345013)
      d.clock.step()
      d.io.enq.valid.poke(false)
      d.io.valid.expect(true.B)
      d.io.debugPc.expect(BigInt("80000ffe", 16))
      d.io.debugInst.expect(BigInt("12345013", 16))
      d.io.clear.poke(true); d.clock.step(); d.io.clear.poke(false)
      val random = new scala.util.Random(0x46424442L)
      for (cycle <- 0 until 200) {
        d.io.clear.poke(cycle % 43 == 42)
        d.io.ready.poke(cycle % 19 >= 8)
        d.io.enq.valid.poke(random.nextBoolean())
        d.io.enq.bits.pc.poke(0x80002000L + cycle * 16)
        val rawMask = random.nextInt(16)
        val cutoff = random.nextInt(5) - 1
        d.io.enq.bits.raw_mask.poke(rawMask)
        d.io.enq.bits.mask.poke(rawMask & ((1 << (cutoff + 1)) - 1))
        d.io.enq.bits.edge_inst.poke(cycle % 7 == 0)
        d.io.enq.bits.ftq_idx.poke(cycle % 8)
        d.io.enq.bits.cfiPosition.valid.poke(cycle % 3 == 0)
        d.io.enq.bits.cfiPosition.bits.poke(cycle % 4)
        for (i <- 0 until 4) {
          d.io.enq.bits.insts(i).poke(if ((cycle + i) % 2 == 0) 0x0001 else 0x00100093)
          d.io.enq.bits.exp_insts(i).poke(0x00100093)
        }
        d.clock.step()
      }
      d.io.enq.valid.poke(false); d.io.ready.poke(true); d.io.clear.poke(false)
      d.clock.step(20)
    }
    println("PASS: debug-on/off RTL storage, original edge PC/instruction, and 200-cycle functional comparison")
  }
}
