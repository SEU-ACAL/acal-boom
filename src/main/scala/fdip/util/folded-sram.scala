package boom.fdip.util

import chisel3._
import chisel3.util._

/**
 * Fold several logical rows into one physical synchronous SRAM word.
 *
 * A logical request uses the high address bits to select the physical row and
 * the low bits to select one folded slot.  Each way occupies one field in a
 * slot.  The write mask is therefore a field mask, so an update to one way or
 * one slot never overwrites the other fields in the physical word.
 *
 * The module intentionally has a simple valid interface.  Its read result has
 * the normal SyncReadMem one-cycle latency, while the write port is available
 * in the same cycle as the read port.  Concurrent writes to the requested
 * logical row are forwarded per way when readWriteBypass is enabled (default),
 * defining write-first response data. With bypass disabled, responses come
 * directly from the SRAM; the caller must not rely on the value of a field
 * read and written in the same cycle.
 * Physical SRAM mappings must return valid data for fields that are not
 * written on a physical-word collision (for example a read-first macro).
 * A macro that corrupts the whole word on a collision is not supported.
 * Reset and predictor-specific training forwarding are handled by the caller.
 */
class FoldedSyncReadMem[T <: Data](
  gen: T,
  set: Int,
  fold: Int = 1,
  way: Int = 1,
  readWriteBypass: Boolean = true
) extends Module
{
  require(set > 0 && isPow2(set), s"logical SRAM depth must be a power of two: $set")
  require(fold > 0 && isPow2(fold), s"fold must be a power of two: $fold")
  require(set % fold == 0, s"logical depth $set must be divisible by fold $fold")
  require(way > 0, s"way must be positive: $way")

  private val physicalRows = set / fold
  private val slotWidth = log2Ceil(fold)

  val io = IO(new Bundle {
    val raddr = Input(UInt(log2Ceil(set max 2).W))
    val ren   = Input(Bool())
    val rdata = Output(Vec(way, gen))

    val waddr = Input(UInt(log2Ceil(set max 2).W))
    val wen   = Input(Bool())
    val wdata = Input(Vec(way, gen))
    val wmask = Input(Vec(way, Bool()))
  })

  // Use a ground type per field so a Bundle's constituent fields do not
  // accidentally turn one entry mask into several memory mask segments.
  private val mem = SyncReadMem(physicalRows,
    Vec(fold * way, UInt(gen.getWidth.W)),
    if (readWriteBypass) SyncReadMem.ReadFirst else SyncReadMem.Undefined)

  private val rphysical_addr = io.raddr >> slotWidth
  private val wphysical_addr = io.waddr >> slotWidth
  private val s1_read_word = mem.read(rphysical_addr, io.ren)

  private val s1_read_slot = if (fold == 1) {
    0.U(1.W)
  } else {
    RegEnable(io.raddr(slotWidth - 1, 0), io.ren)
  }

  for (w <- 0 until way) {
    val slot_data = VecInit((0 until fold).map(slot => s1_read_word(slot * way + w)))
    val read_data = Mux1H(UIntToOH(s1_read_slot, fold), slot_data).asTypeOf(gen)
    io.rdata(w) := read_data
  }

  if (readWriteBypass) {
    // Compare the logical row: another folded slot needs no bypass, although
    // the physical macro must still support that word-level collision.
    val write_hit = io.ren && io.wen && io.raddr === io.waddr
    val s1_bypass_mask = RegNext(VecInit(io.wmask.map(_ && write_hit)),
      VecInit(Seq.fill(way)(false.B)))
    val s1_bypass_data = RegEnable(io.wdata, write_hit)
    for (w <- 0 until way) {
      when (s1_bypass_mask(w)) { io.rdata(w) := s1_bypass_data(w) }
    }
  }

  private val write_word = Wire(Vec(fold * way, UInt(gen.getWidth.W)))
  private val write_mask = Wire(Vec(fold * way, Bool()))
  for (slot <- 0 until fold) {
    for (w <- 0 until way) {
      val field = slot * way + w
      write_word(field) := io.wdata(w).asUInt
      write_mask(field) := io.wen && io.wmask(w) &&
        (if (fold == 1) true.B else io.waddr(slotWidth - 1, 0) === slot.U)
    }
  }

  when (io.wen) {
    mem.write(wphysical_addr, write_word, write_mask)
  }
}
