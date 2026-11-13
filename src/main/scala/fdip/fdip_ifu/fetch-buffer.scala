//******************************************************************************
// Copyright (c) 2018 - 2019, The Regents of the University of California (Regents).
// All Rights Reserved. See LICENSE and LICENSE.SiFive for license details.
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
//------------------------------------------------------------------------------
// Fetch Buffer
//------------------------------------------------------------------------------
//------------------------------------------------------------------------------
//
// Takes a FetchBundle and converts into a vector of MicroOps.

package boom.fdip.ifu

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.{Parameters}
import freechips.rocketchip.rocket.{MStatus, BP, BreakpointUnit}

import boom.fdip.common._
import boom.fdip.util.{BoolToChar, MaskUpper}
import boom.fdip.ifu._
import boom.perf._
/**
 * Bundle that is made up of converted MicroOps from the Fetch Bundle
 * input to the Fetch Buffer. This is handed to the Decode stage.
 */
class FetchBufferResp(implicit p: Parameters) extends BoomBundle
{
  val uops = Vec(coreWidth, Valid(new MicroOp()))
}

/**
 * Buffer to hold fetched packets and convert them into a vector of MicroOps
 * to give the Decode stage
 *
 * @param num_entries effectively the number of full-sized fetch packets we can hold.
 */
class FetchBuffer(implicit p: Parameters) extends BoomModule
  with HasBoomCoreParameters
  with HasBoomFrontendParameters
{
  val numEntries = numFetchBufferEntries
  val io = IO(new BoomBundle {
    val enq = Flipped(Decoupled(new FetchBundle()))
    val deq = new DecoupledIO(new FetchBufferResp())

    // Was the pipeline redirected? Clear/reset the fetchbuffer.
    val clear = Input(Bool())
  })

  require (numEntries > fetchWidth)
  require (numEntries % coreWidth == 0)
  val numRows = numEntries / coreWidth

  val ram = Reg(Vec(numEntries, new MicroOp))
  ram.suggestName("fb_uop_ram")
  val deq_vec = Wire(Vec(numRows, Vec(coreWidth, new MicroOp)))

  val head = RegInit(1.U(numRows.W))
  val tail = RegInit(1.U(numEntries.W))

  val maybe_full = RegInit(false.B)

  //-------------------------------------------------------------
  // **** Enqueue Uops ****
  //-------------------------------------------------------------
  // Step 1: Convert FetchPacket into a vector of MicroOps.
  // Step 2: Generate one-hot write indices.
  // Step 3: Write MicroOps into the RAM.

  def rotateLeft(in: UInt, k: Int) = {
    val n = in.getWidth
    Cat(in(n-k-1,0), in(n-1, n-k))
  }

  val might_hit_head = (1 until fetchWidth).map(k => VecInit(rotateLeft(tail, k).asBools.zipWithIndex.filter
    {case (e,i) => i % coreWidth == 0}.map {case (e,i) => e}).asUInt).map(tail => head & tail).reduce(_|_).orR
  val at_head = (VecInit(tail.asBools.zipWithIndex.filter {case (e,i) => i % coreWidth == 0}
    .map {case (e,i) => e}).asUInt & head).orR
  val do_enq = !(at_head && maybe_full || might_hit_head)

  io.enq.ready := do_enq

  // Input microops.
  val in_mask = Wire(Vec(fetchWidth, Bool()))
  val in_uops = Wire(Vec(fetchWidth, new MicroOp()))
  dontTouch(in_uops)
  // Step 1: Convert FetchPacket into a vector of MicroOps.
  for(i<- 0 until fetchWidth) {
    val pc = (fetchAlign(io.enq.bits.pc) + (i << 1).U)

    in_uops(i)                := DontCare
    in_mask(i)                := io.enq.valid && io.enq.bits.mask(i)
    in_uops(i).edge_inst      := false.B
    in_uops(i).debug_pc       := (if (enableFetchBufferDebug) pc else 0.U)
    in_uops(i).pc_lob         := pc

    in_uops(i).is_sfb         := io.enq.bits.sfbs(i) || io.enq.bits.shadowed_mask(i)

    if (i == 0) {
      when (io.enq.bits.edge_inst) {
        if (enableFetchBufferDebug) {
          in_uops(i).debug_pc := fetchAlign(io.enq.bits.pc) - 2.U
        }
        in_uops(i).pc_lob    := pc //这个之后会处理，这里只需要和输入pc一致就可以
        in_uops(i).edge_inst := true.B
      }
    }
    in_uops(i).ftq_idx        := io.enq.bits.ftq_idx
    in_uops(i).inst           := io.enq.bits.exp_insts(i)
    in_uops(i).debug_inst     := (if (enableFetchBufferDebug) io.enq.bits.insts(i) else 0.U)
    in_uops(i).is_rvc         := io.enq.bits.insts(i)(1,0) =/= 3.U
    in_uops(i).taken          := io.enq.bits.cfiPosition.bits === Mux(in_uops(i).is_rvc || in_uops(i).edge_inst, i.U, (i + 1).U) && io.enq.bits.cfiPosition.valid

    in_uops(i).xcpt_pf_if     := io.enq.bits.xcpt_pf_if
    in_uops(i).xcpt_ae_if     := io.enq.bits.xcpt_ae_if
    in_uops(i).bp_debug_if    := io.enq.bits.bp_debug_if_oh(i)
    in_uops(i).bp_xcpt_if     := io.enq.bits.bp_xcpt_if_oh(i)

    in_uops(i).debug_fsrc     := DontCare
  }


  // Step 2. Generate one-hot write indices.
  val enq_idxs = Wire(Vec(fetchWidth, UInt(numEntries.W)))

  def inc(ptr: UInt) = {
    val n = ptr.getWidth
    Cat(ptr(n-2,0), ptr(n-1))
  }

  // PreChecker only removes a suffix of raw_mask. For every surviving lane,
  // its raw prefix count equals its final prefix count. Compute candidate
  // slots without waiting for the late correction mask or enqueue valid.
  def rotateTail(k: UInt): UInt =
    (Cat(tail, tail) << k)(2 * numEntries - 1, numEntries)
  val raw_mask = io.enq.bits.raw_mask.asBools
  val rank = (0 until fetchWidth).map { i =>
    if (i == 0) 0.U else PopCount(raw_mask.take(i))
  }
  for (i <- 0 until fetchWidth) {
    enq_idxs(i) := rotateTail(rank(i))
  }
  // Advance only by admitted uops, including zero when enqueue valid is low.
  val enq_idx = rotateTail(PopCount(in_mask))

  // Step 3: Write MicroOps into the RAM.
  for (j <- 0 until numEntries) {
    // Distinct surviving ranks and numEntries > fetchWidth make this one-hot.
    val writeSel = VecInit((0 until fetchWidth).map { i =>
      in_mask(i) && enq_idxs(i)(j)
    })
    when (do_enq && writeSel.asUInt.orR) {
      ram(j) := Mux1H(writeSel, in_uops)
    }
  }

  if (!enableFetchBufferDebug) {
    // Override the conditional whole-uop writes so these two fields have no
    // mask/enqueue/hold feedback. Constant propagation removes their storage;
    // preserve the MicroOp interface and all functional fields.
    for (j <- 0 until numEntries) {
      ram(j).debug_pc := 0.U
      ram(j).debug_inst := 0.U
    }
  }

  //-------------------------------------------------------------
  // **** Dequeue Uops ****
  //-------------------------------------------------------------

  val tail_collisions = VecInit((0 until numEntries).map(i =>
                          head(i/coreWidth) && (!maybe_full || (i % coreWidth != 0).B))).asUInt & tail
  val slot_will_hit_tail = (0 until numRows).map(i => tail_collisions((i+1)*coreWidth-1, i*coreWidth)).reduce(_|_)
  val will_hit_tail = slot_will_hit_tail.orR

  val do_deq = io.deq.ready && !will_hit_tail

  val deq_valids = (~MaskUpper(slot_will_hit_tail)).asBools

  // Generate vec for dequeue read port.
  for (i <- 0 until numEntries) {
    deq_vec(i/coreWidth)(i%coreWidth) := ram(i)
  }

  io.deq.bits.uops zip deq_valids           map {case (d,v) => d.valid := v}
  io.deq.bits.uops zip Mux1H(head, deq_vec) map {case (d,q) => d.bits  := q}
  io.deq.valid := deq_valids.reduce(_||_)

  if (p(BoomXSPerfEnableKey)) {
    // Occupancy includes slots already decoded from a partial row: head only
    // releases storage when the entire row retires. Observe existing pointers
    // rather than maintain another queue state that could drift on clear.
    val headSlot = OHToUInt(head) * coreWidth.U
    val tailSlot = OHToUInt(tail)
    val occupied = Mux(headSlot === tailSlot,
      Mux(maybe_full, numEntries.U, 0.U),
      Mux(tailSlot > headSlot, tailSlot - headSlot,
        numEntries.U + tailSlot - headSlot))
    val freeSlots = numEntries.U - occupied
    val incoming = PopCount(io.enq.bits.mask)
    val fitsMask = incoming <= freeSlots
    val fitsAfterDeq = incoming <= (freeSlots +& Mux(do_deq, coreWidth.U, 0.U))
    val enqValid = io.enq.valid && !io.clear
    val enqFire = enqValid && io.enq.ready
    val enqStall = enqValid && !io.enq.ready
    val deqValid = io.deq.valid && !io.clear

    XSPerfSeqAccumulate("fb_enq", !io.clear, Seq(
      ("valid", io.enq.valid),
      ("fire", io.enq.fire),
      ("stall", io.enq.valid && !io.enq.ready)
    ))
    // Exclusive classification of rejected packets. Credit only a complete
    // row release; partial decode does not advance the storage head.
    XSPerfSeqAccumulate("fb_enq_stall", enqStall, Seq(
      ("mask_fits", fitsMask),
      ("deq_fits", !fitsMask && fitsAfterDeq),
      ("space", !fitsMask && !fitsAfterDeq)
    ))
    XSPerfSeqAccumulate("fb_deq", !io.clear, Seq(
      ("valid", io.deq.valid),
      ("fire", io.deq.fire),
      ("stall", io.deq.valid && !io.deq.ready),
      ("row_release", do_deq)
    ))
    XSPerfAccumulate("fb_enq_stall_decode_stall", enqStall && deqValid && !io.deq.ready)
    XSPerfAccumulate("fb_enq_instr", Mux(enqFire, incoming, 0.U))
    XSPerfAccumulate("fb_occupancy_sum", Mux(io.clear, 0.U, occupied))
    XSPerfSeqAccumulate("fb_occupancy", !io.clear, Seq(
      ("empty", occupied === 0.U),
      ("room_fetch", occupied =/= 0.U && freeSlots >= fetchWidth.U),
      ("tight", freeSlots =/= 0.U && freeSlots < fetchWidth.U),
      ("full", freeSlots === 0.U)
    ))
    XSPerfSeqAccumulate("fb_enq_size", enqFire,
      (0 to fetchWidth).map(n => (n.toString, incoming === n.U)))
  }

  //-------------------------------------------------------------
  // **** Update State ****
  //-------------------------------------------------------------

  when (do_enq) {
    tail := enq_idx
    when (in_mask.reduce(_||_)) {
      maybe_full := true.B
    }
  }

  when (do_deq) {
    head := inc(head)
    maybe_full := false.B
  }

  when (io.clear) {
    head := 1.U
    tail := 1.U
    maybe_full := false.B
  }

  // TODO Is this necessary?
  when (reset.asBool) {
    io.deq.bits.uops map { u => u.valid := false.B }
  }

}
