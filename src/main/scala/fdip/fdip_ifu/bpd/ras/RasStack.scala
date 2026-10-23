package boom.fdip.ifu.bpd.ras

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import boom.fdip.ifu.bpd.common.HasCircularQueuePtrHelper

/* Persistent stack inspired by XiangShan. */
class BoomRasStack(implicit p: Parameters) extends RasModule()(p)
    with HasCircularQueuePtrHelper {
  class RasIO extends Bundle {
    val spec = new RasSpecIO
    val commit = new RasCommitIO
    val redirect = new RasRedirectIO
    val meta = Output(new RasInternalMeta)
    val specNearOverflow = Output(Bool())
  }
  val io = IO(new RasIO)

  private val specQueue = RegInit(VecInit(Seq.fill(RasSpecQueueSize)(0.U.asTypeOf(new RasEntry))))
  private val commitStack = RegInit(VecInit(Seq.fill(RasCommitStackSize)(0.U.asTypeOf(new RasEntry))))
  private val specNos = RegInit(VecInit(Seq.fill(RasSpecQueueSize)(
    RasPtr(false.B, 0.U, RasSpecQueueSize))))

  // SSP indexes the speculative top in the committed stack; CSP is its
  // committed counterpart. TOSR is the speculative top, TOSW the next write,
  // and BOS the oldest speculative entry that has not been reclaimed.
  private val ssp = RegInit(0.U(log2Ceil(RasCommitStackSize).W))
  private val csp = RegInit(0.U(log2Ceil(RasCommitStackSize).W))
  private val tosr = RegInit(RasPtr(true.B, (RasSpecQueueSize - 1).U, RasSpecQueueSize))
  private val tosw = RegInit(RasPtr(false.B, 0.U, RasSpecQueueSize))
  private val bos = RegInit(RasPtr(false.B, 0.U, RasSpecQueueSize))
  private val sctr = RegInit(0.U(RasStackCounterWidth.W))
  private val counterMax = ((BigInt(1) << RasStackCounterWidth) - 1).U

  private def ptrInc(ptr: UInt): UInt =
    Mux(ptr === (RasCommitStackSize - 1).U, 0.U, ptr + 1.U)
  private def ptrDec(ptr: UInt): UInt =
    Mux(ptr === 0.U, (RasCommitStackSize - 1).U, ptr - 1.U)

  private def tosrInRange(currTosr: RasPtr, currTosw: RasPtr): Bool =
    !isBefore(currTosr, bos) && isBefore(currTosr, currTosw)
  val aheadTopEntry = RegInit(0.U.asTypeOf(new RasEntry))
  val aheadNos = RegInit(RasPtr(false.B, 0.U, RasSpecQueueSize))

  val writeBypass = RegInit(false.B)
  val writeBypassEntry = Reg(new RasEntry)
  val writeBypassNos = Reg(new RasPtr(RasSpecQueueSize))

  private def getTop(currSsp: UInt, currTosr: RasPtr, currTosw: RasPtr,enableBypass: Bool): RasEntry =
    Mux(enableBypass, writeBypassEntry, Mux(tosrInRange(currTosr, currTosw), specQueue(currTosr.value), commitStack(currSsp)))

  val specTopEntry = getTop(ssp, tosr, tosw, writeBypass)
  val specTopNos = Mux(writeBypass, writeBypassNos, specNos(tosr.value))

  // Redirect always restores the checkpoint, including redirects caused by
  // ordinary branches. Its optional RAS action then replaces the prediction.
  val base = Wire(new RasInternalMeta)
  base := Mux(io.redirect.valid, io.redirect.meta, io.meta)
  val pop = Mux(io.redirect.valid, io.redirect.isRet, io.spec.fire && io.spec.popValid)
  val push = Mux(io.redirect.valid, io.redirect.isCall, io.spec.fire && io.spec.pushValid)
  val pushAddr = Mux(io.redirect.valid, io.redirect.callAddr, io.spec.pushAddr)

  // Push and pop are alternatives. Compute push from the checkpoint/current
  // top directly, without passing through the pop pointer/counter logic.
  val baseTop = Mux(io.redirect.valid, getTop(base.ssp, base.tosr, base.tosw,false.B), getTop(base.ssp, base.tosr, base.tosw,writeBypass))
  val repeatPush = baseTop.retAddr === pushAddr && base.sctr < counterMax
  val pushCtr = Mux(repeatPush, base.sctr + 1.U, 0.U)
  val writeEntry = WireInit(baseTop)
  val writeNos = WireInit(base.tosr)
  when(push) {
    writeEntry.retAddr  := pushAddr
    writeEntry.ctr      := pushCtr
    writeNos            := base.tosr
  }

  /*
  如果实现下一拍push
  需要考虑
  1. 栈顶需要bypass最新的push，否则栈顶会慢一拍
  */
  val realPush = RegNext(push)
  val realPushAddr = RegEnable(pushAddr,push)
  val realBaseTop = RegEnable(baseTop,push)
  val realBase = RegEnable(base,push)
  val realRepeatPush = realBaseTop.retAddr === realPushAddr && realBase.sctr < counterMax
  val realPushCtr = Mux(realRepeatPush, realBase.sctr + 1.U, 0.U)
  val realEntry = WireInit(realBaseTop)
  when(realPush){
    realEntry.retAddr := realPushAddr
    realEntry.ctr := realPushCtr
  }


  when(io.redirect.valid && io.redirect.isCall || io.spec.fire && io.spec.pushValid) {
    writeBypassEntry := writeEntry
    writeBypassNos := writeNos
  }

  when((io.redirect.valid && io.redirect.isCall)) {
    writeBypass := true.B
  }.elsewhen(io.redirect.valid) {
    writeBypass := false.B
  }.elsewhen(io.spec.fire && io.spec.pushValid) {
    writeBypass := true.B
  }.otherwise {
    writeBypass := false.B
  }


  /*
  1.last cycle push, this cycle push, use the newest push top ，otherwise use the real top
  2.redirect is ret，use the top after pop
  3.redirect not call or ret， only read the top
  4.spec pop use the top after pop
  5.otherwise use the top
  */

  when((io.redirect.valid && io.redirect.isCall) || io.spec.pushValid) {
    aheadTopEntry := writeEntry
  }.elsewhen(io.redirect.valid && io.redirect.isRet){
    val popSsp  = WireDefault(io.redirect.meta.ssp)
    val popSctr = WireDefault(io.redirect.meta.sctr)
    val popTosr = io.redirect.meta.nos
    val popTosw = io.redirect.meta.tosw

    when(io.redirect.meta.sctr > 0.U) {
      popSctr := io.redirect.meta.sctr - 1.U
      popSsp  := io.redirect.meta.ssp
    }.elsewhen(tosrInRange(popTosr, popTosw)) {
      popSsp  := ptrDec(io.redirect.meta.ssp)
      popSctr := specQueue(popTosr.value).ctr
    }.otherwise {
      popSsp  := ptrDec(io.redirect.meta.ssp)
      popSctr := commitStack(ptrDec(io.redirect.meta.ssp)).ctr
    }
    // We are deciding top for the next cycle, no need to use bypass here
    aheadTopEntry := getTop(popSsp, popTosr, popTosw,false.B)
  }.elsewhen(io.redirect.valid){
    aheadTopEntry := baseTop
  }.elsewhen(io.spec.fire && io.spec.popValid){
    val popSsp  = Wire(UInt(log2Ceil(RasCommitStackSize).W))
    val popSctr = Wire(UInt(RasStackCounterWidth.W))
    val popTosr = base.nos
    val popTosw = base.tosw

    when(base.sctr > 0.U) {
      popSctr := base.sctr - 1.U
      popSsp  := base.ssp
    }.elsewhen(tosrInRange(popTosr, popTosw)) {
      popSsp  := ptrDec(base.ssp)
      popSctr := specQueue(popTosr.value).ctr
    }.otherwise {
      popSsp  := ptrDec(base.ssp)
      popSctr := commitStack(ptrDec(base.ssp)).ctr
    }
    // We are deciding top for the next cycle, no need to use bypass here
    aheadTopEntry := getTop(popSsp, popTosr, popTosw,false.B)
  }.elsewhen(realPush){
    aheadTopEntry := realEntry
  }.otherwise{
    aheadTopEntry := getTop(ssp, tosr, tosw,false.B)
  }



  //one cycle delay
  when(realPush) {
    specQueue(realBase.tosw.value).retAddr := realPushAddr
    specQueue(realBase.tosw.value).ctr := realPushCtr
    specNos(realBase.tosw.value) := realBase.tosr
  }
  when(io.redirect.valid || io.spec.fire) {
    ssp := base.ssp
    sctr := base.sctr
    tosr := base.tosr
    tosw := base.tosw
    when(push) {

      tosr := base.tosw
      tosw := base.tosw.inc()
      sctr := pushCtr
      when(!repeatPush) {
        ssp := ptrInc(base.ssp)
      }
    }.elsewhen(pop) {
      val popTosr = Mux(tosrInRange(base.tosr, base.tosw),
        Mux(tosrInRange(base.nos, base.tosw), base.nos, bos.dec()), base.tosr)
      tosr := popTosr
      when(base.sctr > 0.U) {
        sctr := base.sctr - 1.U
      }.otherwise {
        ssp := ptrDec(base.ssp)
        sctr := getTop(ptrDec(base.ssp), popTosr, base.tosw, false.B).ctr
      }
    }
  }

  // Entries are registers, so a push written at this edge is visible to the
  // next cycle's top/link reads without the delayed-write bypass of an SRAM.
  val commitBase = Mux(io.commit.metaSsp =/= csp, io.commit.metaSsp, csp)
  val commitTop = commitStack(commitBase)
  when(io.commit.valid) {
    when(io.commit.pushValid) {
      when(commitTop.retAddr === io.commit.pushAddr && commitTop.ctr < counterMax) {
        commitStack(commitBase).ctr := commitTop.ctr + 1.U
        csp := commitBase
      }.otherwise {
        csp := ptrInc(commitBase)
        commitStack(ptrInc(commitBase)).retAddr := io.commit.pushAddr
        commitStack(ptrInc(commitBase)).ctr := 0.U
      }
    }.elsewhen(io.commit.popValid) {
      when(commitTop.ctr > 0.U) {
        csp := commitBase
        commitStack(commitBase).ctr := commitTop.ctr - 1.U
      }.otherwise {
        csp := ptrDec(commitBase)
      }
    }
    when(io.commit.pushValid) {
      bos := io.commit.metaTosw
    }.elsewhen(distanceBetween(io.commit.metaTosw, bos) > 2.U) {
      bos := io.commit.metaTosw.dec()
    }
  }

  io.spec.popAddr := aheadTopEntry.retAddr
  io.meta.ssp := ssp
  io.meta.sctr := sctr
  // A reclaimed predecessor must stay outside the live interval as the ring
  // wraps. Otherwise an ancient pointer can alias a newly allocated entry.
  io.meta.tosr := Mux(tosrInRange(tosr, tosw), tosr, bos.dec())
  io.meta.tosw := tosw
  io.meta.nos := specTopNos

  io.specNearOverflow := distanceBetween(tosw, bos) > (RasSpecQueueSize - 2).U
}
