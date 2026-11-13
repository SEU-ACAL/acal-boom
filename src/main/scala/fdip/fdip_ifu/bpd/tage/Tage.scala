package boom.fdip.ifu.bpd.tage

import chisel3._
import chisel3.util._

import org.chipsalliance.cde.config.{Field, Parameters}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._

import boom.fdip.common._
import boom.fdip.util.{BoomCoreStringPrefix, FoldedSyncReadMem, MaskLower, WrapInc}
import boom.fdip.ifu._
import boom.fdip.ifu.bpd._
import boom.perf._

import scala.math.min
class TageTable(val nRows: Int, val tagSz: Int, val histLength: Int, val uBitPeriod: Int)
  (implicit p: Parameters) extends TageModule()(p)
  with HasBoomFrontendParameters
{
  require(histLength <= globalHistoryLength)

  val io = IO( new Bundle {
    val readReq = Input(Vec(TageNways, Valid(new TageTableReadReq(nRows))))
    val readResp = Output(Vec(TageNways,new TageTableReadResp()))

    val writeReq = Input(Valid(new TageTableWriteReq(nRows)))
    val writeEntryAccepted = Output(Vec(TageNways, Bool()))
    val writeUsefulAccepted = Output(Vec(TageNways, Bool()))
    val clearUseful = Output(Valid(UInt(log2Ceil(nRows).W)))
  })

  val doing_reset = RegInit(true.B)
  val reset_idx = RegInit(0.U(log2Ceil(nRows).W))
  reset_idx := reset_idx + doing_reset
  when (reset_idx === (nRows-1).U) { doing_reset := false.B }



  // Ways share the hash index within a table.  Different history tables keep
  // their own SRAMs and independent read/write addresses.
  val usefulCnt = Module(new FoldedSyncReadMem(UInt(2.W), nRows,
    fold = tageParams.usefulSRAMFold, way = TageNways, readWriteBypass = false))
  val table = Module(new FoldedSyncReadMem(new TageEntry, nRows,
    way = TageNways, readWriteBypass = false))

  table.io.ren := io.readReq.head.valid
  table.io.raddr := io.readReq.head.bits.setIdx
  usefulCnt.io.ren := io.readReq.head.valid
  usefulCnt.io.raddr := io.readReq.head.bits.setIdx
  for (i <- 1 until TageNways) {
    assert(io.readReq(i).valid === io.readReq.head.valid,
      "TAGE SRAM ways must share their read enable")
    when (io.readReq(i).valid) {
      assert(io.readReq(i).bits.setIdx === io.readReq.head.bits.setIdx,
        "TAGE SRAM ways must share their read index")
    }
  }

  val clear_u_ctr = RegInit(0.U((log2Ceil(uBitPeriod) + log2Ceil(nRows) + 1).W))


  val clear_u_pause = clear_u_ctr(log2Ceil(uBitPeriod)-1,0) === 0.U && RegNext(clear_u_ctr(log2Ceil(uBitPeriod)-1,0) =/= 0.U)
  val clear_u_idx = RegInit(0.U(nRows.W))
  val doing_clear_u = RegInit(false.B)


  // SRAM contents are unknown until the reset sweep finishes. Qualify the
  // response with the state at read launch, including the last reset write,
  // so early prediction metadata cannot train useAltOnNa with unknown data.
  val readResponseValid = RegNext(!doing_reset && io.readReq.head.valid, false.B)
  for(i <- 0 until TageNways){
    val readEntryResp = table.io.rdata(i)
    val readUsefulResp = usefulCnt.io.rdata(i)
    io.readResp(i).valid := readResponseValid && readEntryResp.valid
    io.readResp(i).ctr := readEntryResp.ctr
    io.readResp(i).tag := readEntryResp.tag
    io.readResp(i).u   := Mux(doing_clear_u, 0.U, readUsefulResp)
  }





  when(doing_clear_u && clear_u_idx === (nRows-1).U) { doing_clear_u := false.B }
  .elsewhen (clear_u_pause) { doing_clear_u := true.B }

  when(doing_clear_u && clear_u_idx === (nRows-1).U){
    clear_u_idx := 0.U
  }.elsewhen(doing_clear_u) { clear_u_idx := clear_u_idx + 1.U }

  when (doing_reset) { clear_u_ctr := 1.U } .otherwise { clear_u_ctr := clear_u_ctr + 1.U }
  io.clearUseful.valid := !doing_reset && doing_clear_u
  io.clearUseful.bits := clear_u_idx
  table.io.wen := doing_reset || io.writeEntryAccepted.asUInt.orR
  table.io.waddr := Mux(doing_reset, reset_idx, io.writeReq.bits.setIdx)
  usefulCnt.io.wen := doing_reset || doing_clear_u || io.writeUsefulAccepted.asUInt.orR
  usefulCnt.io.waddr := Mux(doing_reset, reset_idx,
    Mux(doing_clear_u, clear_u_idx, io.writeReq.bits.setIdx))
  for(i <- 0 until TageNways) {
    io.writeEntryAccepted(i) := !doing_reset && io.writeReq.valid &&
      io.writeReq.bits.writeEntry(i) && io.writeReq.bits.wayMask(i)
    io.writeUsefulAccepted(i) := !doing_reset && !doing_clear_u &&
      io.writeReq.valid && io.writeReq.bits.writeUseful(i) && io.writeReq.bits.wayMask(i)

    usefulCnt.io.wmask(i) := doing_reset || doing_clear_u || io.writeUsefulAccepted(i)
    usefulCnt.io.wdata(i) := Mux(doing_reset || doing_clear_u, 0.U, io.writeReq.bits.u(i))
    table.io.wmask(i) := doing_reset || io.writeEntryAccepted(i)
    table.io.wdata(i) := Mux(doing_reset, 0.U.asTypeOf(new TageEntry), io.writeReq.bits.entry(i))
  }
}





class TageBranchPredictor(implicit p: Parameters) extends TageModule()(p)
{
  val params = tageParams


  val io = IO(new TagePredictorIO)
  val tageNTables = TageTables
  val tables = params.tableInfo map {
    case (n, l, s) => {
      val t = Module(new TageTable(n, s, l, params.uBitPeriod))
      t
    }
  }

  /** Simulator-only traces used to correlate TAGE lookup state with updates. */
  class TagePredictionTrace extends Bundle {
    val tableIdx   = UInt(log2Ceil(tageNTables max 2).W)
    val wayIdx     = UInt(log2Ceil(TageNways max 2).W)
    val startPc    = UInt(vaddrBitsExtended.W)
    val cfiPosition = UInt(log2Ceil(fetchBytes).W)
    // History and tag before the BTB position is mixed into the lookup tag.
    val ghist      = UInt(globalHistoryLength.W)
    val idx        = UInt(log2Ceil(params.tableInfo.map(_._1).max).W)
    val baseTag    = UInt(params.tagBits.W)
    val storedTag  = UInt(params.tagBits.W)
    val lookupTag  = UInt(params.tagBits.W)
    val hit        = Bool()
    val taken      = Bool()
    val ctr        = UInt(3.W)
    val valid      = Bool()
    val u          = UInt(2.W)
  }

  class TageTrainTrace extends Bundle {
    val tableIdx  = UInt(log2Ceil(tageNTables max 2).W)
    val wayIdx    = UInt(log2Ceil(TageNways max 2).W)
    // Allocation-decision context, repeated on each write row of an event.
    val providerIdx        = UInt(log2Ceil(tageNTables max 2).W)
    val providerValid      = Bool()
    val allocateMask       = UInt(tageNTables.W)
    val selectedAllocTable = UInt(log2Ceil(tageNTables max 2).W)
    val providerIsLongest  = Bool()
    val startPc   = UInt(vaddrBitsExtended.W)
    val cfiPosition = UInt(log2Ceil(fetchBytes).W)
    val ghist      = UInt(globalHistoryLength.W)
    val idx       = UInt(log2Ceil(params.tableInfo.map(_._1).max).W)
    val baseTag    = UInt(params.tagBits.W)
    val tag       = UInt(params.tagBits.W)
    // `taken` is the counter update direction; actualTaken is the branch direction.
    val actualTaken = Bool()
    val cfiValid  = Bool()
    val mispredict = Bool()
    val taken     = Bool()
    val ctr       = UInt(3.W)
    val valid     = Bool()
    val u         = UInt(2.W)
    val allocate  = Bool()
  }

  private val tagePredictionTrace = ChiselDB.createTable("TagePredictionTrace", new TagePredictionTrace)
  private val tageTrainTrace = ChiselDB.createTable("TageTrainTrace", new TageTrainTrace)

  def compute_folded_hist(histLength: Int, hist: UInt, l: Int) = {
    val nChunks = (histLength + l - 1) / l
    val hist_chunks = (0 until nChunks) map {i =>
      hist(min((i+1)*l, histLength)-1, i*l)
    }
    hist_chunks.reduce(_^_)
  }

  def compute_tag_and_hash(unhashed_idx: UInt, hist: UInt, tagSz: Int, nRows: Int, histLength: Int) = {
    val idx_history = compute_folded_hist(histLength, hist, log2Ceil(nRows))
    val idx = (unhashed_idx ^ idx_history)(log2Ceil(nRows)-1,0)
    val tag_history = compute_folded_hist(histLength, hist, tagSz)
    val tag1_history = compute_folded_hist(histLength, hist, tagSz-1)
    val tag = ((unhashed_idx >> log2Ceil(nRows)) ^ tag_history ^ Cat(tag1_history,0.U))(tagSz-1,0)
    (idx, tag)
  }

  def compute_folded_tag_and_hash(unhashed_idx: UInt, folded: PhrFoldedHistories,
                                  tagSz: Int, nRows: Int, histLength: Int) = {
    val idx = (unhashed_idx ^ folded(histLength, log2Ceil(nRows)))(log2Ceil(nRows)-1, 0)
    val tag = ((unhashed_idx >> log2Ceil(nRows)) ^ folded(histLength, tagSz) ^
      Cat(folded(histLength, tagSz-1), 0.U(1.W)))(tagSz-1, 0)
    (idx, tag)
  }

  def lookup_hash(unhashed_idx: UInt, hist: UInt, folded: PhrFoldedHistories, table: Int) = {
    val (rows, length, tagWidth) = params.tableInfo(table)
    if (bpdParameters.phr.useFoldedHistory)
      compute_folded_tag_and_hash(unhashed_idx, folded, tagWidth, rows, length)
    else compute_tag_and_hash(unhashed_idx, hist, tagWidth, rows, length)
  }

  def inc_ctr(ctr: UInt, taken: Bool): UInt = {
    Mux(!taken, Mux(ctr === 0.U, 0.U, ctr - 1.U),
                Mux(ctr === 7.U, 7.U, ctr + 1.U))
  }
  val s0_idx       = io.s0_pc>>instOffsetBits.U
  val s1_idx       = RegNext(s0_idx)
  val s2_idx       = RegNext(s1_idx)
  val s3_idx       = RegNext(s2_idx)


  val s0_valid     = io.s0_valid
  val s1_valid     = RegNext(s0_valid)
  val s2_valid     = RegNext(s1_valid)
  val s3_valid     = RegNext(s2_valid)

  val s0_pc        = io.s0_pc
  val s1_pc        = RegNext(s0_pc)
  val s2_pc        = RegNext(s1_pc)

  val useAltOnNa   = RegInit(VecInit(Seq.fill(NumUseAltOnNa)((1<<(UseAltOnNaWidth-1)).U(UseAltOnNaWidth.W))))

	val tableResults = Wire(Vec(tables.size, Vec(TageNways, new TageTableReadResp())))

  io.tage_pred.taken.foreach { x =>
    x.valid := false.B
    x.bits := false.B
  }
  io.tage_pred.selectedEntry.foreach { x =>
    x := 0.U.asTypeOf(x)
  }
  io.meta := 0.U.asTypeOf(io.meta)
  def inc_u(u: UInt, inc: Bool): UInt = {
    Mux(inc, Mux(u === 3.U, 3.U, u + 1.U), u)
  }


  val s0_hash = (0 until tageNTables).map(i => lookup_hash(s0_idx, io.s0_ghist, io.s0_foldedPhr, i))
  for(i <- 0 until tageNTables) {
    for(j <- 0 until TageNways) {
      tables(i).io.readReq(j).valid := s0_valid
      tables(i).io.readReq(j).bits.setIdx := s0_hash(i)._1
      tableResults(i)(j) := tables(i).io.readResp(j)
    }
	}

  val s1_ghist = RegNext(io.s0_ghist)
  // Match the SRAM request and PC/PHR pipeline, including bubbles and replay.
  val s1_foldedPhr = RegNext(io.s0_foldedPhr)
  val s1_hash = (0 until tageNTables).map(i => lookup_hash(s1_idx, s1_ghist, s1_foldedPhr, i))

	val s1_tag = WireInit(VecInit(io.fromBtb.s1_position.map{btb=>
    VecInit((0 until tageNTables).map{idx=>
      s1_hash(idx)._2 ^ btb
    })
	}))

  val s1_hashIdx = VecInit(s1_hash.map(_._1))
  // Each BTB slot has one lookup tag per history table. Compare the SRAM
  // response in S1, then register the hits alongside the entries for S2.
  val s1_hitMask = VecInit(s1_tag.map { tags =>
    VecInit(tables.zip(tags).map { case (table, tag) =>
      VecInit(table.io.readResp.map { resp =>
        resp.valid && resp.tag === tag
      })
    })
  })
  val s2_hashIdx = RegNext(s1_hashIdx)
  val s2_ghist = RegNext(s1_ghist)

  val s2_hitMask = RegNext(s1_hitMask)
	val s2_tageResults = RegNext(tableResults)
  val s2_baseWeak = RegNext(io.fromBtb.s1_weak)
	val s2_tag = RegNext(s1_tag)
	val s2_results = io.fromBtb.results

	s2_results.zipWithIndex.foreach { case (branch, i) =>
		val position =  branch.bits.cfiPosition
    // Branch attributes arrive with the BTB result in S2. TAGE only provides
    // direction predictions for conditional branches.
    val hitMask = s2_hitMask(i)
		for (tableIdx <- 0 until tageNTables; wayIdx <- 0 until TageNways) {
			val traceEntry = s2_tageResults(tableIdx)(wayIdx)
			val tagePredictionTraceRecord = Wire(new TagePredictionTrace)
			tagePredictionTraceRecord.tableIdx := tableIdx.U
			tagePredictionTraceRecord.wayIdx := wayIdx.U
			tagePredictionTraceRecord.startPc := s2_pc
			tagePredictionTraceRecord.cfiPosition := position
			tagePredictionTraceRecord.ghist := s2_ghist
			tagePredictionTraceRecord.idx := s2_hashIdx(tableIdx)
			tagePredictionTraceRecord.baseTag := s2_tag(i)(tableIdx) ^ position
			tagePredictionTraceRecord.storedTag := traceEntry.tag
			tagePredictionTraceRecord.lookupTag := s2_tag(i)(tableIdx)
			tagePredictionTraceRecord.hit := hitMask(tableIdx)(wayIdx)
			tagePredictionTraceRecord.taken := traceEntry.ctr(2)
			tagePredictionTraceRecord.ctr := traceEntry.ctr
			tagePredictionTraceRecord.valid := traceEntry.valid
			tagePredictionTraceRecord.u := traceEntry.u
			tagePredictionTrace.log(
				tagePredictionTraceRecord,
				branch.valid && s2_valid,
				s"predict-t${tableIdx}-w${i}-way${wayIdx}"
			)(clock, reset)
		}
    val predictConditional = s2_valid && branch.valid && branch.bits.attribute.isConditional
    val providerHitTableMask = hitMask.map(_.asUInt.orR && predictConditional)
    val hasProvider = providerHitTableMask.reduce(_||_)
    val providerOH = PriorityEncoderOH(providerHitTableMask.reverse).reverse
    val providerIdx = OHToUInt(providerOH)
    val providerHitwayMask = VecInit(PriorityEncoderOH(hitMask(providerIdx)))
    // val providerWayEntry = Mux1H(providerOH, s2_tageResults)
    val providerWayEntry = hitMask.zip(s2_tageResults).map { case (mask, entries) =>
      Mux1H(PriorityEncoderOH(mask), entries)
    }
    val providerFinalEntry = Mux1H(providerOH, providerWayEntry)

    val hitWithoutProviderMask = VecInit(providerHitTableMask.zip(providerOH).map{case(h,p)=>h && !p})
    val hasAlt = hasProvider && hitWithoutProviderMask.reduce(_||_)
    val altOH = PriorityEncoderOH(hitWithoutProviderMask.reverse).reverse
    val altIdx = OHToUInt(altOH)
    val altHitwayMask = VecInit(PriorityEncoderOH(hitMask(altIdx)))
    // val altWayEntry = Mux1H(altOH, s2_tageResults)
    val altWayEntry = hitMask.zip(s2_tageResults).map { case (mask, entries) =>
      Mux1H(PriorityEncoderOH(mask), entries)
    }
    val altFinalEntry = Mux1H(altOH, altWayEntry)

    val altConf = Mux(hasAlt, (altFinalEntry.ctr=/=3.U && altFinalEntry.ctr=/=4.U), !s2_baseWeak(i))
    val useAltOnNaIdx = Cat(providerIdx,altConf)
    val useAltOnNaPredValue = (0 to 1).map{i=>
      val idx=  Cat(providerIdx,i.U)
      useAltOnNa(idx)
    }
    val useAltOnNaValue = Mux(altConf,useAltOnNaPredValue(1),useAltOnNaPredValue(0))
    val isUseAlt = useAltOnNaValue(UseAltOnNaWidth-1) === 1.U && (providerFinalEntry.ctr===3.U || providerFinalEntry.ctr===4.U)
    //TODO: add alt sel
    val useProvider = hasProvider && !isUseAlt
    val providerTaken = providerFinalEntry.ctr(2)
    val altOrBasePred = Mux(hasAlt, altFinalEntry.ctr(2), branch.bits.taken)
    val selectedTableOH = VecInit(providerOH.zip(altOH).map { case (provider, alt) =>
      Mux(useProvider, provider, alt)
    })
    val selectedTableIdx = Mux(useProvider, providerIdx, altIdx)
    val selectedWayEntry = Mux1H(selectedTableOH, s2_tageResults)
    val selectHitwayMask = Mux(useProvider, providerHitwayMask, altHitwayMask)
    val selectedFinalEntry = Mux1H(selectHitwayMask, selectedWayEntry)
    val selectedLookupTag = Mux1H(selectedTableOH, s2_tag(i))
    val selectedIdx = Mux1H(selectedTableOH, s2_hashIdx)



    val preAllocTableMask = WireInit(VecInit(
      (0 until tageNTables).map{t=>
        VecInit((0 until TageNways).map{way=>
          (!s2_tageResults(t)(way).valid || s2_tageResults(t)(way).u === 0.U &&
          (s2_tageResults(t)(way).ctr === 3.U || s2_tageResults(t)(way).ctr === 4.U)) &&
          (t.U > providerIdx)
        })
      }
    ))
    io.tage_pred.taken(i).valid := useProvider || hasAlt
    io.tage_pred.taken(i).bits := Mux(useProvider, providerTaken, altFinalEntry.ctr(2))
    io.tage_pred.selectedEntry(i).valid := useProvider || hasAlt
    io.tage_pred.selectedEntry(i).tableIdx := selectedTableIdx
    io.tage_pred.selectedEntry(i).idx := selectedIdx
    io.tage_pred.selectedEntry(i).lookupTag := selectedLookupTag
    io.tage_pred.selectedEntry(i).storedTag := selectedFinalEntry.tag
    io.tage_pred.selectedEntry(i).ctr := selectedFinalEntry.ctr
    io.tage_pred.selectedEntry(i).ghist := s2_ghist
    io.meta.provider(i).valid := hasProvider
    io.meta.provider(i).bits  := OHToUInt(providerOH) 
    io.meta.altOrBasePred(i) := altOrBasePred
    io.meta.useProvider(i) := useProvider
    io.meta.alt_differs(i)    := altOrBasePred =/= providerTaken
    io.meta.provider_u(i)     := providerFinalEntry.u
    io.meta.provider_ctr(i)   := providerFinalEntry.ctr
    io.meta.allocate(i).valid := preAllocTableMask.asUInt.orR
    io.meta.allocate(i).bits  := VecInit(preAllocTableMask.map(_.asUInt))
    io.meta.provider_wayMask(i) := providerHitwayMask.asUInt
    io.meta.altConf(i) := altConf
	}



/* 
Train Stage
 */
  val t0_valid = io.train.valid
  val t0_tageMeta = io.train.bits.tageMeta
  val t0_btbMeta = io.train.bits.btbMeta
  val t0_br_mask = io.train.bits.brMask
  val t0_cfi = io.train.bits.cfi
  val t0_pc = io.train.bits.startPc
  val t0_instOffset = t0_pc(log2Ceil(fetchBytes)-1, 1)
  val t0_cfiInRange = t0_cfi.valid && t0_cfi.position >= t0_instOffset
  val t0_ghist = io.train.bits.phr
  val t0_idx = (t0_pc)>>instOffsetBits.U
  
  // val t0_providerOH = t0_tageMeta.provider(t0_cfi.position)

  val tageUBitPeriod = TageUsefulPeriod
  val t0_hash = (0 until tageNTables).map { tableIdx =>
    lookup_hash(t0_idx, t0_ghist, io.train_foldedPhr, tableIdx)
  }
  val t0_hashIdx = VecInit(t0_hash.map(_._1))
  val t0_hashTag = VecInit(t0_hash.map(_._2))
  // Physical slots retain write events; only the next-write pointer advances.
  val ctrWriteBypass = RegInit(VecInit(Seq.fill(params.writeBypassEntries)(
    0.U.asTypeOf(new TageWriteBypass))))
  val bypassWritePtr = RegInit(0.U((log2Ceil(params.writeBypassEntries) max 1).W))
  val bypassWriteSlotOH = UIntToOH(bypassWritePtr, params.writeBypassEntries)

  // Compare physical slots in parallel, then prioritize matches by event age.
  def newestBypassHit(hits: Vec[Bool]): UInt = {
    val choices = (0 until params.writeBypassEntries).map { next =>
      val order = (1 to params.writeBypassEntries).map { age =>
        (next + params.writeBypassEntries - age) % params.writeBypassEntries
      }
      val selected = PriorityEncoderOH(VecInit(order.map(hits(_))).asUInt)
      VecInit((0 until params.writeBypassEntries).map { slot =>
        selected(order.indexOf(slot))
      }).asUInt
    }
    Mux1H(bypassWriteSlotOH, choices)
  }

  class TrainProviderInfo extends Bundle {
    val tableOH = UInt(tageNTables.W)
    val wayMask = UInt(TageNways.W)
    val btbCondHit = Bool()
    val normalEligible = Bool()
    val endCfiEligible = Bool()
    val usefulPositionEligible = Bool()
    val usefulAltEligible = Bool()
    val usefulCorrectEligible = Bool()
    val altOnNaIdx = UInt(UseAltOnNaIdxWidth.W)
    val incUseAltOnNa = Bool()
    val decUseAltOnNa = Bool()
  }
  val t0_providerInfo = VecInit(t0_tageMeta.provider.zip(t0_btbMeta).zipWithIndex.map {
    case ((provider, btb), idx) =>
      val info = Wire(new TrainProviderInfo)
      val normalPosition = !t0_cfi.valid || btb.bits.position < t0_cfi.position
      val endCfiPosition = t0_cfi.valid && t0_cfi.attribute.isConditional &&
        t0_cfi.position === btb.bits.position
      val btbCondHit = btb.valid && btb.bits.hit && btb.bits.attribute.isConditional &&
        btb.bits.position >= t0_instOffset
      info.tableOH := Mux(provider.valid, UIntToOH(provider.bits, tageNTables), 0.U)
      info.wayMask := t0_tageMeta.provider_wayMask(idx)
      info.btbCondHit := btbCondHit
      info.normalEligible := btbCondHit && normalPosition
      info.endCfiEligible := btbCondHit && endCfiPosition
      info.usefulPositionEligible := btbCondHit && (normalPosition || endCfiPosition)
      info.usefulAltEligible := info.usefulPositionEligible && t0_tageMeta.alt_differs(idx)
      info.usefulCorrectEligible := info.usefulAltEligible && Mux(endCfiPosition,
        t0_tageMeta.provider_ctr(idx)(2) === t0_cfi.taken,
        !t0_tageMeta.provider_ctr(idx)(2))

      // Preserve useAltOnNa's original qualification, independent of BTB hit/type.
      val altNeedUpdate = provider.valid &&
        (t0_tageMeta.provider_ctr(idx) === 3.U || t0_tageMeta.provider_ctr(idx) === 4.U) &&
        t0_tageMeta.alt_differs(idx)
      val providerNormal = provider.valid && btb.valid &&
        btb.bits.position >= t0_instOffset && normalPosition
      val providerIsCfi = provider.valid && btb.valid && t0_cfi.valid &&
        btb.bits.position === t0_cfi.position
      info.altOnNaIdx := Cat(provider.bits, t0_tageMeta.altConf(idx))
      info.incUseAltOnNa := altNeedUpdate &&
        (providerNormal && t0_tageMeta.provider_ctr(idx)(2) =/= 0.U ||
          providerIsCfi && t0_tageMeta.provider_ctr(idx)(2) =/= t0_cfi.taken)
      info.decUseAltOnNa := altNeedUpdate &&
        (providerNormal && t0_tageMeta.provider_ctr(idx)(2) === 0.U ||
          providerIsCfi && t0_tageMeta.provider_ctr(idx)(2) === t0_cfi.taken)
      info
  })
  /*
  mispred的项: 首先看是否hitBTB，如果hit 并且有provider
    1. 如果provider是最长的，那么不需要allocate
    2. 如果provider不是最长的，那么需要allocate
    3. provider的Ctr同样需要更新
    4. 如果没有provider，那么需要allocate第一个表
    5. allocate 可以randrom alloc,高位表随机选一个 Ctr weak u=0的 或者！valid
  对于正常的项:
    1.hitBTB并且有provider，那么更新provider的Ctr和U
    2.如果预测是alt给出的，更新alt的Ctr
  allocate和正常更新的table撞了如何解决?
    */
  val t0_mispredHitTableMask = t0_btbMeta.zipWithIndex.map{case(btb,btbIdx)=>
    val mispredHit = btb.valid && btb.bits.hit  && btb.bits.attribute.isConditional&&
      t0_cfiInRange && t0_cfi.attribute.isConditional &&
      t0_cfi.mispredict && (btb.bits.position === t0_cfi.position)
    mispredHit
  }
  // which BTB entry is the provider of the mispredicted branch, if any
  val t0_mispredHitTableMetaIdx = PriorityEncoder(t0_mispredHitTableMask)
  val t0_mispredHitTableMeta = t0_tageMeta.provider(t0_mispredHitTableMetaIdx)
  val t0_mispredHasProvider = t0_mispredHitTableMask.reduce(_||_) && t0_mispredHitTableMeta.valid
  //provider是不是最长的，此时无法分配
  val t0_providerIsLongest = t0_mispredHasProvider && (t0_mispredHitTableMeta.bits === (TageTables - 1).U)
  //TODO:allocate 算法可以优化
  val t0_providerWeakCorrect = t0_mispredHasProvider &&
  (t0_tageMeta.provider_ctr(t0_mispredHitTableMetaIdx) === 3.U ||
  t0_tageMeta.provider_ctr(t0_mispredHitTableMetaIdx) === 4.U) &&
  t0_tageMeta.provider_ctr(t0_mispredHitTableMetaIdx)(2) === t0_cfi.taken

  val t0_needAllocate = t0_cfiInRange && t0_cfi.attribute.isConditional && t0_cfi.mispredict && !t0_providerIsLongest &&
    !(t0_tageMeta.provider(t0_mispredHitTableMetaIdx).valid && !t0_tageMeta.useProvider(t0_mispredHitTableMetaIdx) && t0_providerWeakCorrect)
  val t0_canAllocate = t0_tageMeta.allocate(t0_mispredHitTableMetaIdx).valid || !t0_mispredHitTableMask.reduce(_||_)
  val t0_randAlloc = random.LFSR(width = 12)(tageNTables - 1, 0)
  val t0_allocWayMasks = t0_tageMeta.allocate(t0_mispredHitTableMetaIdx).bits
  val t0_allocTableMask = VecInit(t0_allocWayMasks.map(_.orR)).asUInt
  val t0_randAllocMask = t0_randAlloc & t0_allocTableMask
  val t0_finalAllocMask  = Mux(t0_randAllocMask.orR,t0_randAllocMask,t0_allocTableMask)
  val t0_allocateTableIdx = Mux(
    t0_mispredHitTableMask.reduce(_||_) && t0_tageMeta.allocate(t0_mispredHitTableMetaIdx).valid,
    PriorityEncoder(t0_finalAllocMask),
    0.U)
  val t0_randAllocWayWidth = log2Ceil(TageNways max 2)
  val t0_randAllocWay = random.LFSR(width = t0_randAllocWayWidth max 2)(t0_randAllocWayWidth - 1, 0)
  val t0_randAllocWayMask = UIntToOH(t0_randAllocWay, TageNways)
  val t0_allocateWayMask = Mux(t0_mispredHitTableMask.reduce(_||_) && t0_tageMeta.allocate(t0_mispredHitTableMetaIdx).valid,
          Mux(t0_allocWayMasks(t0_allocateTableIdx).andR,t0_randAllocWayMask,PriorityEncoderOH(t0_allocWayMasks(t0_allocateTableIdx))),t0_randAllocWayMask)

  // T0 prepares stable lookup keys before the training pipeline register.
  // Keep the newest-state lookup in T1 so back-to-back updates see the previous
  // request's accepted SRAM write through ctrWriteBypass.
  val t0_providerIdx = VecInit(t0_tageMeta.provider.map { provider =>
    t0_hashIdx(provider.bits)
  })
  val t0_providerTag = VecInit(t0_tageMeta.provider.zip(t0_btbMeta).map {
    case (provider, btb) => t0_hashTag(provider.bits) ^ btb.bits.position
  })

  // One committed training request per cycle; bubbles must not repeat writes.
  // Capture hashes now rather than delaying the checkpoint pointer and reading
  // the live PHR ring again after it may have changed.
  val t1_valid = RegNext(t0_valid, false.B)
  val t1_pc = RegEnable(t0_pc, t0_valid)
  val t1_ghist = RegEnable(t0_ghist, t0_valid)
  val t1_cfi = RegEnable(t0_cfi, t0_valid)
  val t1_btbMeta = RegEnable(t0_btbMeta, t0_valid)
  val t1_tageMeta = RegEnable(t0_tageMeta, t0_valid)
  val t1_hashIdx = RegEnable(t0_hashIdx, t0_valid)
  val t1_hashTag = RegEnable(t0_hashTag, t0_valid)
  val t1_providerIdx = RegEnable(t0_providerIdx, t0_valid)
  val t1_providerTag = RegEnable(t0_providerTag, t0_valid)
  val t1_providerInfo = RegEnable(t0_providerInfo, t0_valid)
  val t1_needAllocate = RegEnable(t0_needAllocate, t0_valid)
  val t1_canAllocate = RegEnable(t0_canAllocate, t0_valid)
  val t1_allocateTableIdx = RegEnable(t0_allocateTableIdx, t0_valid)
  val t1_allocateWayMask = RegEnable(t0_allocateWayMask, t0_valid)
  val t1_allocTableMask = RegEnable(t0_allocTableMask, t0_valid)
  val t1_mispredHasProvider = RegEnable(t0_mispredHasProvider, t0_valid)
  val t1_mispredHitTableMeta = RegEnable(t0_mispredHitTableMeta, t0_valid)
  val t1_providerIsLongest = RegEnable(t0_providerIsLongest, t0_valid)
  val t1_allocTableOH = RegEnable(
    Mux(t0_needAllocate && t0_canAllocate,
      UIntToOH(t0_allocateTableIdx, tageNTables), 0.U(tageNTables.W)), t0_valid)
  val t1_instOffset = t1_pc(log2Ceil(fetchBytes)-1, 1)

  val t1_providerState = t1_tageMeta.provider.zip(t1_btbMeta).zipWithIndex.map {
    case ((provider, btb), idx) =>
      val tableOH = t1_providerInfo(idx).tableOH
      val providerWayMask = t1_providerInfo(idx).wayMask
      val bypassWayHits = ctrWriteBypass.map { entry =>
        VecInit((0 until TageNways).map { way =>
          val bypassIdx = Mux1H(tableOH, (0 until tageNTables).map(t => entry.idx(t)(way)))
          val bypassTag = Mux1H(tableOH, (0 until tageNTables).map(t => entry.tag(t)(way)))
          val bypassValid = Mux1H(tableOH, (0 until tageNTables).map(t => entry.valid(t)(way)))
          provider.valid && providerWayMask(way) && bypassValid &&
            bypassIdx === t1_providerIdx(idx) &&
            bypassTag === t1_providerTag(idx)
        })
      }
      val altOnNaIdx = t1_providerInfo(idx).altOnNaIdx
      val incUseAltOnNa = t1_providerInfo(idx).incUseAltOnNa
      val decUseAltOnNa = t1_providerInfo(idx).decUseAltOnNa

      val bypassHits = VecInit(bypassWayHits.map(_.reduce(_ || _)))
      val bypassCtrByEntry = ctrWriteBypass.zip(bypassWayHits).map { case (entry, entryWayHit) =>
        Mux1H(entryWayHit, (0 until TageNways).map { way =>
          Mux1H(tableOH, (0 until tageNTables).map(t => entry.ctr(t)(way)))
        })
      }
      // Counter-only writes must not hide an older useful-counter write.
      val bypassUWayHits = ctrWriteBypass.zip(bypassWayHits).map { case (entry, entryWayHit) =>
        VecInit((0 until TageNways).map { way =>
          entryWayHit(way) && Mux1H(tableOH, (0 until tageNTables).map(t => entry.uValid(t)(way)))
        })
      }
      val bypassUHits = VecInit(bypassUWayHits.map(_.reduce(_ || _)))
      val bypassUByEntry = ctrWriteBypass.zip(bypassUWayHits).map { case (entry, entryWayHit) =>
        Mux1H(entryWayHit, (0 until TageNways).map { way =>
          Mux1H(tableOH, (0 until tageNTables).map(t => entry.u(t)(way)))
        })
      }
      val bypassCtr = Mux1H(newestBypassHit(bypassHits), bypassCtrByEntry)
      val bypassU = Mux1H(newestBypassHit(bypassUHits), bypassUByEntry)
      (Mux(bypassHits.asUInt.orR, bypassCtr, t1_tageMeta.provider_ctr(idx)),
        Mux(bypassUHits.asUInt.orR, bypassU, t1_tageMeta.provider_u(idx)),altOnNaIdx, incUseAltOnNa, decUseAltOnNa)
  }
  val t1_providerCtr = VecInit(t1_providerState.map(_._1))
  val t1_providerU = VecInit(t1_providerState.map(_._2))
  val t1_altOnNaIdx = VecInit(t1_providerState.map(_._3))
  val t1_incUseAltOnNa = VecInit(t1_providerState.map(_._4))
  val t1_decUseAltOnNa = VecInit(t1_providerState.map(_._5))

  useAltOnNa.zipWithIndex.foreach{case(reg,idx)=>
    val matchIdxMask = t1_altOnNaIdx.map(_ === idx.U)
    val incMask = VecInit(matchIdxMask.zip(t1_incUseAltOnNa).map{case(m,inc)=>m && inc})
    val decMask = VecInit(matchIdxMask.zip(t1_decUseAltOnNa).map{case(m,dec)=>m && dec})
    val incCtr = PopCount(incMask)
    val decCtr = PopCount(decMask)
    val isInc = incCtr > decCtr
    val update = incCtr >0.U || decCtr > 0.U
    val step = Mux(isInc, incCtr - decCtr, decCtr - incCtr)

    val newVal = Mux(isInc, Mux(reg +& step >= (((1<<UseAltOnNaWidth)-1).U), (((1<<UseAltOnNaWidth)-1).U), reg + step),
      Mux(update,Mux(reg < step, 0.U, reg - step),reg))
    when(t1_valid && update){
      useAltOnNa(idx) := newVal
    }
  }

  /*
    CTR taken 111 和NT 000都不更新
    br_mask 可以得到不taken cfi可以得到taken 信息
     */
    val t1_providerUpdateInfo = (0 until tageNTables).map{i=>
      val t1_wayInfo = (0 until TageNways).map{way =>
        val updateInfo = t1_tageMeta.provider.zip(t1_btbMeta).zipWithIndex.map{case((p,btb),idx)=>

          val info = t1_providerInfo(idx)
          val hasProvider = t1_valid && info.tableOH(i) && info.wayMask(way)
          val normalHit = hasProvider && info.normalEligible
          val endCfiHit = hasProvider && info.endCfiEligible

          val normalNeedUpdateCtr = normalHit && t1_providerCtr(idx) =/= 0.U
          val normalIncCtr = normalHit && !normalNeedUpdateCtr

          val endCfiNeedUpdateCtr =  endCfiHit &&
          !(t1_providerCtr(idx) === 7.U && t1_cfi.taken ||
          t1_providerCtr(idx) === 0.U && !t1_cfi.taken)
          val endCfiIncCtr = endCfiNeedUpdateCtr && t1_cfi.taken


          //normal默认是不taken
          // Useful updates require a provider/BTB position match, disagreement
          // with the alternate predictor, a correct provider prediction, and U<3.
          val usefulProviderCandidate = hasProvider
          val usefulBtbCandidate = hasProvider && info.btbCondHit
          val usefulPositionCandidate = hasProvider && info.usefulPositionEligible
          val usefulAltCandidate = hasProvider && info.usefulAltEligible
          val usefulCorrectCandidate = hasProvider && info.usefulCorrectEligible
          val usefulNotSaturatedCandidate = usefulCorrectCandidate &&
            t1_providerU(idx) =/= 3.U
          val normalNeedUpdateUseful = usefulNotSaturatedCandidate && normalHit
          val endCfiNeedUpdateUseful = usefulNotSaturatedCandidate && endCfiHit

          (endCfiNeedUpdateCtr || normalNeedUpdateCtr,
            endCfiIncCtr || normalIncCtr,
            endCfiNeedUpdateUseful || normalNeedUpdateUseful,
            normalHit || endCfiHit,
            usefulProviderCandidate,
            usefulBtbCandidate,
            usefulPositionCandidate,
            usefulAltCandidate,
            usefulCorrectCandidate,
            usefulNotSaturatedCandidate)
        }
        val needUpdateCtr = VecInit(updateInfo.map(_._1))
        val incCtr        = VecInit(updateInfo.map(_._2))
        val updateUseful  = VecInit(updateInfo.map(_._3))
        val hits             = VecInit(updateInfo.map(_._4))
        val hitPosition = Mux1H(hits, t1_btbMeta.map(_.bits.position))
        (needUpdateCtr.reduce(_||_), incCtr.reduce(_||_), updateUseful.reduce(_||_),hits, hitPosition,
          VecInit(updateInfo.map(_._5)), VecInit(updateInfo.map(_._6)),
          VecInit(updateInfo.map(_._7)), VecInit(updateInfo.map(_._8)),
          VecInit(updateInfo.map(_._9)), VecInit(updateInfo.map(_._10)))
      }
      t1_wayInfo
    }
    val t1_providerUpdateNeed = t1_providerUpdateInfo.map { ways =>
      VecInit(ways.map(_._1))
    }
    val t1_providerUpdateInc = t1_providerUpdateInfo.map { ways =>
      VecInit(ways.map(_._2))
    }
    val t1_providerUpdateUseful = t1_providerUpdateInfo.map { ways =>
      VecInit(ways.map(_._3))
    }
    val t1_hitBtbVec = t1_providerUpdateInfo.map { ways =>
      ways.map(_._4)
    }
    val t1_hitPosition = t1_providerUpdateInfo.map { ways =>
      VecInit(ways.map(_._5))
    }
    for (i <- 0 until tageNTables) {
      val allocTable = t1_allocTableOH(i)
      val writeWayMask = VecInit((0 until TageNways).map { way =>
        val doAlloc = allocTable && t1_allocateWayMask(way)
        val doUpdate = t1_providerUpdateNeed(i)(way) ||
          t1_providerUpdateUseful(i)(way)
        doAlloc || doUpdate
      })

      tables(i).io.writeReq.valid := t1_valid && writeWayMask.asUInt.orR
      tables(i).io.writeReq.bits.setIdx := t1_hashIdx(i)
      tables(i).io.writeReq.bits.wayMask := writeWayMask

      for (j <- 0 until TageNways) {
        val doAlloc = allocTable && t1_allocateWayMask(j)
        val doUpdate = t1_providerUpdateNeed(i)(j) ||
          t1_providerUpdateUseful(i)(j)
        val writeEntryEn = t1_valid && (doAlloc || doUpdate)
        val hitBtbVec = t1_hitBtbVec(i)(j)
        val hitBtb = hitBtbVec.reduce(_ || _)
        val hitTageCtr = Mux1H(hitBtbVec, t1_providerCtr)
        val hitTageU = Mux1H(hitBtbVec, t1_providerU)
        val hitPosition = t1_hitPosition(i)(j)
        val hitNewCtr = Mux(
          t1_providerUpdateNeed(i)(j),
          inc_ctr(hitTageCtr, t1_providerUpdateInc(i)(j)),
          hitTageCtr)
        val hitNewU = inc_u(hitTageU, t1_providerUpdateUseful(i)(j))
        val trainPosition = Mux(doAlloc, t1_cfi.position, hitPosition)
        val trainIsEndCfi = t1_cfi.valid &&
          t1_cfi.attribute.isConditional && hitBtb &&
          hitPosition === t1_cfi.position
        val trainActualTaken = Mux(
          doAlloc,
          t1_cfi.taken,
          trainIsEndCfi && t1_cfi.taken)

        tables(i).io.writeReq.bits.writeEntry(j)   := writeEntryEn
        tables(i).io.writeReq.bits.writeUseful(j)  := t1_valid &&
          (doAlloc || t1_providerUpdateUseful(i)(j))
        tables(i).io.writeReq.bits.entry(j).valid  := writeEntryEn
        tables(i).io.writeReq.bits.entry(j).tag    :=
          t1_hashTag(i) ^ Mux(doAlloc, t1_cfi.position, hitPosition)
        tables(i).io.writeReq.bits.entry(j).ctr    :=
          Mux(doAlloc, Mux(t1_cfi.taken, 4.U, 3.U), hitNewCtr)
        tables(i).io.writeReq.bits.u(j)            :=
          Mux(doAlloc, 0.U(2.W), hitNewU)
        val writeReq = tables(i).io.writeReq
        val tageTrainTraceRecord = Wire(new TageTrainTrace)
        tageTrainTraceRecord.tableIdx := i.U
        tageTrainTraceRecord.wayIdx := j.U
        // Preserve the allocation context for both allocation and ordinary
        // update writes so T5-only masks can be distinguished from selection
        // among multiple eligible tables.
        tageTrainTraceRecord.providerIdx := t1_mispredHitTableMeta.bits
        tageTrainTraceRecord.providerValid := t1_mispredHasProvider
        tageTrainTraceRecord.allocateMask := t1_allocTableMask
        tageTrainTraceRecord.selectedAllocTable := t1_allocateTableIdx
        tageTrainTraceRecord.providerIsLongest := t1_providerIsLongest
        tageTrainTraceRecord.startPc := t1_pc
        tageTrainTraceRecord.cfiPosition := trainPosition
        tageTrainTraceRecord.ghist := t1_ghist
        tageTrainTraceRecord.idx := t1_hashIdx(i)
        tageTrainTraceRecord.baseTag := t1_hashTag(i)
        tageTrainTraceRecord.tag := writeReq.bits.entry(j).tag
        tageTrainTraceRecord.actualTaken := trainActualTaken
        tageTrainTraceRecord.cfiValid := doAlloc || trainIsEndCfi
        tageTrainTraceRecord.mispredict := doAlloc ||
          (trainIsEndCfi && t1_cfi.mispredict)
        tageTrainTraceRecord.taken := Mux(
          doAlloc, t1_cfi.taken, t1_providerUpdateInc(i)(j))
        tageTrainTraceRecord.ctr := writeReq.bits.entry(j).ctr
        tageTrainTraceRecord.valid := writeReq.bits.entry(j).valid
        tageTrainTraceRecord.u := writeReq.bits.u(j)
        tageTrainTraceRecord.allocate := doAlloc
        tageTrainTrace.log(
          tageTrainTraceRecord,
          writeReq.valid && writeReq.bits.writeEntry(j) &&
            writeReq.bits.wayMask(j),
          s"train-write-t${i}-way${j}"
        )(clock, reset)
      }
    }

    // Aging updates physical slots in place, even when there is no write event.
    for (entry <- 0 until params.writeBypassEntries;
         i <- 0 until tageNTables; j <- 0 until TageNways) {
      when(tables(i).io.clearUseful.valid && ctrWriteBypass(entry).valid(i)(j) &&
        ctrWriteBypass(entry).idx(i)(j) === tables(i).io.clearUseful.bits) {
        ctrWriteBypass(entry).uValid(i)(j) := true.B
        ctrWriteBypass(entry).u(i)(j) := 0.U
      }
    }
    val ctrWrites = VecInit(tables.map(_.io.writeEntryAccepted.asUInt.orR))
    val bypassAnyWrite = ctrWrites.asUInt.orR
    when (bypassAnyWrite) {
      bypassWritePtr := (if (params.writeBypassEntries == 1) 0.U
        else WrapInc(bypassWritePtr, params.writeBypassEntries))
    }
    for (slot <- 0 until params.writeBypassEntries) {
      for (i <- 0 until tageNTables) {
        val writeReq = tables(i).io.writeReq.bits
        for (j <- 0 until TageNways) {
          val accepted = tables(i).io.writeEntryAccepted(j)
          val clearThisRow = tables(i).io.clearUseful.valid &&
            writeReq.setIdx === tables(i).io.clearUseful.bits
          // Retire every old valid bit in the overwritten event slot.
          when(bypassWriteSlotOH(slot) && bypassAnyWrite) {
            ctrWriteBypass(slot).valid(i)(j) := accepted
            ctrWriteBypass(slot).uValid(i)(j) := tables(i).io.writeUsefulAccepted(j) ||
              (accepted && clearThisRow)
          }
          // Payload enables depend only on this table/way's accepted write.
          when(bypassWriteSlotOH(slot) && accepted) {
            ctrWriteBypass(slot).idx(i)(j) := writeReq.setIdx
            ctrWriteBypass(slot).tag(i)(j) := writeReq.entry(j).tag
            ctrWriteBypass(slot).ctr(i)(j) := writeReq.entry(j).ctr
            ctrWriteBypass(slot).u(i)(j) := Mux(clearThisRow, 0.U, writeReq.u(j))
          }
        }
      }
    }

    XSPerfAccumulate("tage_train", t1_valid)
    XSPerfAccumulate("tage_train_cfi", t1_valid && t1_cfi.valid)
    XSPerfAccumulate("tage_train_cond", t1_valid && t1_cfi.valid && t1_cfi.attribute.isConditional)
    XSPerfAccumulate("tage_train_mispred", t1_valid && t1_cfi.valid && t1_cfi.mispredict)
    XSPerfAccumulate("tage_provider_hit", Mux(t1_valid, PopCount(t1_tageMeta.provider.map(_.valid)), 0.U))
    XSPerfAccumulate("tage_provider_longest", t1_valid && t1_providerIsLongest)
    XSPerfAccumulate("tage_allocate_req", t1_valid && t1_needAllocate)
    XSPerfAccumulate("tage_allocate_do", t1_valid && t1_needAllocate && t1_canAllocate)
    val t1_providerUpdateNeedFlat =
      t1_providerUpdateNeed.flatMap(v => (0 until TageNways).map(v(_)))
    val t1_providerUpdateUsefulFlat =
      t1_providerUpdateUseful.flatMap(v => (0 until TageNways).map(v(_)))
    val t1_hitBtbFlat = t1_hitBtbVec.flatMap { ways =>
      ways.flatMap { branches =>
        branches.indices.map(branches(_))
      }
    }
    val t1_uCandidateProvider = t1_providerUpdateInfo.flatMap { ways =>
      ways.flatMap { info => info._6.indices.map(k => info._6(k)) }
    }
    val t1_uCandidateBtbCond = t1_providerUpdateInfo.flatMap { ways =>
      ways.flatMap { info => info._7.indices.map(k => info._7(k)) }
    }
    val t1_uCandidatePosition = t1_providerUpdateInfo.flatMap { ways =>
      ways.flatMap { info => info._8.indices.map(k => info._8(k)) }
    }
    val t1_uCandidateAltDiffers = t1_providerUpdateInfo.flatMap { ways =>
      ways.flatMap { info => info._9.indices.map(k => info._9(k)) }
    }
    val t1_uCandidateCorrect = t1_providerUpdateInfo.flatMap { ways =>
      ways.flatMap { info => info._10.indices.map(k => info._10(k)) }
    }
    val t1_uCandidateNotSaturated = t1_providerUpdateInfo.flatMap { ways =>
      ways.flatMap { info => info._11.indices.map(k => info._11(k)) }
    }
    XSPerfAccumulate("tage_provider_ctr_update", Mux(t1_valid, PopCount(t1_providerUpdateNeedFlat), 0.U))
    XSPerfAccumulate("tage_provider_u_update", Mux(t1_valid, PopCount(t1_providerUpdateUsefulFlat), 0.U))
    XSPerfAccumulate("tage_provider_hit_entries", Mux(t1_valid, PopCount(t1_hitBtbFlat), 0.U))
    XSPerfAccumulate("tage_u_candidate_provider", Mux(t1_valid, PopCount(t1_uCandidateProvider), 0.U))
    XSPerfAccumulate("tage_u_candidate_btb_cond", Mux(t1_valid, PopCount(t1_uCandidateBtbCond), 0.U))
    XSPerfAccumulate("tage_u_candidate_position", Mux(t1_valid, PopCount(t1_uCandidatePosition), 0.U))
    XSPerfAccumulate("tage_u_candidate_alt_differs", Mux(t1_valid, PopCount(t1_uCandidateAltDiffers), 0.U))
    XSPerfAccumulate("tage_u_candidate_correct", Mux(t1_valid, PopCount(t1_uCandidateCorrect), 0.U))
    XSPerfAccumulate("tage_u_candidate_not_saturated", Mux(t1_valid, PopCount(t1_uCandidateNotSaturated), 0.U))
}
