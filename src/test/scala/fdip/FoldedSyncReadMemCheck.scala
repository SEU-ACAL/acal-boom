package boom.fdip.util

import chisel3._
import chisel3.simulator.EphemeralSimulator._
import _root_.circt.stage.ChiselStage

/** sbt 'boom/Test/runMain boom.fdip.util.FoldedSyncReadMemCheck <rtl-dir>' */
object FoldedSyncReadMemCheck {
  private case class Shape(name: String, sets: Int, bits: Int, fold: Int, ways: Int,
    bypass: Boolean = true)
  private val shapes = Seq(
    Shape("btb-counter", 256, 2, 4, 4),
    Shape("tage-main", 512, 14, 1, 2, bypass = false),
    Shape("tage-useful", 512, 2, 8, 2, bypass = false),
    Shape("tage-long-useful", 1024, 2, 8, 2, bypass = false))

  def main(args: Array[String]): Unit = {
    require(args.length == 1, "provide an isolated RTL output directory")
    for (s <- shapes) {
      val dir = new java.io.File(args.head, s.name).getCanonicalFile
      dir.mkdirs()
      val conf = new java.io.File(dir, "mems.conf")
      ChiselStage.emitSystemVerilogFile(
        new FoldedSyncReadMem(UInt(s.bits.W), s.sets, s.fold, s.ways, s.bypass),
        Array("--target-dir", new java.io.File(dir, "behavioral").toString, "--split-verilog"))
      ChiselStage.emitSystemVerilogFile(
        new FoldedSyncReadMem(UInt(s.bits.W), s.sets, s.fold, s.ways, s.bypass),
        Array("--target-dir", dir.toString, "--split-verilog"),
        Array("--repl-seq-mem", "--repl-seq-mem-file=" + conf.toString))
      val source = scala.io.Source.fromFile(conf)
      val memories = try source.getLines().filter(_.startsWith("name ")).toSeq finally source.close()
      require(memories.size == 1, s"${s.name} must emit one physical memory: $memories")
      val tokens = memories.head.split("\\s+").grouped(2).map(a => a(0) -> a(1)).toMap
      require(tokens("depth").toInt == s.sets / s.fold)
      require(tokens("width").toInt == s.bits * s.fold * s.ways)
      require(tokens("mask_gran").toInt == s.bits)
      require(tokens("ports").split(',').toSet == Set("mwrite", "read"))

      simulate(new FoldedSyncReadMem(UInt(s.bits.W), s.sets, s.fold, s.ways, s.bypass)) { d =>
        val model = Array.fill(s.sets, s.ways)(BigInt(0))
        val random = new scala.util.Random(0x5eed)
        val dataLimit = BigInt(1) << s.bits
        d.io.ren.poke(false)
        d.io.wen.poke(false)
        d.io.raddr.poke(0)
        d.io.waddr.poke(0)
        for (w <- 0 until s.ways) {
          d.io.wdata(w).poke(0)
          d.io.wmask(w).poke(false)
        }
        d.reset.poke(true); d.clock.step(2); d.reset.poke(false)

        def cycle(read: Option[Int], write: Option[(Int, Seq[BigInt], Int)]): Unit = {
          val expected = read.map(idx => model(idx).toVector)
          d.io.ren.poke(read.isDefined)
          d.io.raddr.poke(read.getOrElse(0))
          d.io.wen.poke(write.isDefined)
          val (idx, data, mask) = write.getOrElse((0, Seq.fill(s.ways)(BigInt(0)), 0))
          d.io.waddr.poke(idx)
          for (w <- 0 until s.ways) {
            d.io.wdata(w).poke(data(w))
            d.io.wmask(w).poke((mask & (1 << w)) != 0)
          }
          val forwarded = expected.map(values => values.zipWithIndex.map { case (value, w) =>
            if (s.bypass && write.isDefined && read.contains(idx) && (mask & (1 << w)) != 0) data(w) else value
          })
          d.clock.step()
          for (values <- forwarded; w <- 0 until s.ways) {
            val collision = write.isDefined && read.contains(idx) && (mask & (1 << w)) != 0
            // Without forwarding the written field follows native SRAM
            // collision behavior; check unwritten fields and later reads.
            if (s.bypass || !collision) d.io.rdata(w).expect(values(w))
          }
          if (write.isDefined) {
            for (w <- 0 until s.ways if (mask & (1 << w)) != 0) model(idx)(w) = data(w)
          }
        }
        def data(): Seq[BigInt] = Seq.fill(s.ways)(BigInt(s.bits, random) % dataLimit)
        val allWays = (1 << s.ways) - 1

        // Initialize every logical row with distinct data.  Unlike a reset
        // word write, this also checks the slot address/mask for all rows.
        for (idx <- 0 until s.sets) cycle(None, Some((idx, data(), allWays)))
        for (idx <- 0 until s.sets) cycle(Some(idx), None)

        // Consecutive slots in one word and partial-way writes must not damage
        // siblings. Same-row writes forward only with bypass; without it the
        // written fields are unspecified. Other slots retain their old fields.
        for (slot <- 0 until s.fold; w <- 0 until s.ways) {
          val idx = s.fold + slot
          cycle(Some(idx), Some((idx, data(), 1 << w)))
          if (s.fold > 1) {
            val sibling = s.fold + (slot + 1) % s.fold
            cycle(Some(sibling), Some((idx, data(), allWays)))
          }
          for (sibling <- s.fold until 2 * s.fold) cycle(Some(sibling), None)
        }

        // All-zero mask is a no-op, including a simultaneous read collision.
        cycle(Some(s.sets - 1), Some((s.sets - 1, data(), 0)))
        cycle(Some(s.sets - 1), None)

        // Exercise uninterrupted read throughput, bubbles, independent read
        // and write addresses, and alternating low-address slots.
        for (_ <- 0 until 600) {
          val read = if (random.nextInt(4) == 0) None else Some(random.nextInt(s.sets))
          val write = if (random.nextBoolean()) {
            Some((random.nextInt(s.sets), data(), random.nextInt(1 << s.ways)))
          } else None
          cycle(read, write)
        }
        for (idx <- 0 until s.sets) cycle(Some(idx), None)
      }
      println(s"PASS: ${s.name}: one 1R1W masked memory, slots, partial ways, collision timing (bypass=${s.bypass})")
    }
  }
}
