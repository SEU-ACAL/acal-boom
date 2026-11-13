package boom.fdip.ifu.bpd

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import boom.fdip.common._
import boom.fdip.util._
import boom.perf.ChiselDB

/** Predicted history register with a one-cycle physical write delay. */
class PHR(implicit p: Parameters) extends PHRModule with PhrHelpers {
    class PhrRedirectTrace extends Bundle {
        val cfiPc = UInt(vaddrBitsExtended.W)
        val target = UInt(vaddrBitsExtended.W)
        val taken = Bool()
        val s1Valid = Bool()
        val s2Valid = Bool()
        val ptrBefore = UInt(PHRPtrWidth.W)
        val checkpointPtr = UInt(PHRPtrWidth.W)
        val checkpointLowBits = UInt(PHRHashHighWidth.W)
        val restoredPtr = UInt(PHRPtrWidth.W)
        val restoredLowBits = UInt(PHRHashHighWidth.W)
        val hashLow = UInt(PHRShamt.W)
        val hashHigh = UInt(PHRHashHighWidth.W)
        val historyBefore = UInt(globalHistoryLength.W)
        val historyAtCheckpoint = UInt(globalHistoryLength.W)
        val historyAtRestoredPtr = UInt(globalHistoryLength.W)
    }
    class PhrTrainTrace extends Bundle {
        val startPc = UInt(vaddrBitsExtended.W)
        val cfiPosition = UInt(log2Ceil(fetchBytes).W)
        val target = UInt(vaddrBitsExtended.W)
        val taken = Bool()
        val checkpointPtr = UInt(PHRPtrWidth.W)
        val updatedPtr = UInt(PHRPtrWidth.W)
        val historyAtCheckpoint = UInt(globalHistoryLength.W)
        val historyAtTrainLookup = UInt(globalHistoryLength.W)
        val historyAtUpdatedPtr = UInt(globalHistoryLength.W)
    }
    class PhrPostRedirectTrace extends Bundle {
        val cfiPc = UInt(vaddrBitsExtended.W)
        val expectedPtr = UInt(PHRPtrWidth.W)
        val actualPtr = UInt(PHRPtrWidth.W)
        val history = UInt(globalHistoryLength.W)
    }

    private val redirectTrace = ChiselDB.createTable("PhrRedirectTrace", new PhrRedirectTrace)
    private val trainTrace = ChiselDB.createTable("PhrTrainTrace", new PhrTrainTrace)
    private val postRedirectTrace = ChiselDB.createTable("PhrPostRedirectTrace", new PhrPostRedirectTrace)

    val io = IO(new Bundle {
        val s0_fire = Input(Bool())
        val s1_fire = Input(Bool())
        val s2_fire = Input(Bool())
        val s1Train = Input(new PhrS1Train)
        val phrMeta = Output(new PhrMeta)
        val train = Input(new PhrTrain)
        val s0_phr = Output(UInt(PHRWidth.W))
        val train_phr = Output(UInt(PHRWidth.W))
        val s0_foldedPhr = Output(new PhrFoldedHistories)
        val train_foldedPhr = Output(new PhrFoldedHistories)
    })

    val phr = RegInit(VecInit(Seq.fill(PHRWidth)(false.B)))
    val ptr = RegInit(0.U.asTypeOf(new PhrPtr(PHRWidth)))

    // One delayed physical write, logically bypassed into the current PHR.
    val pendingValid = RegInit(false.B)
    val pendingTaken = RegInit(false.B)
    val pendingLowBits = RegInit(0.U(PHRHashHighWidth.W))
    val pendingShiftBits = RegInit(0.U(PHRShamt.W))
    val pendingBits = Cat(pendingLowBits, pendingShiftBits)

    def readLogical(readPtr: PhrPtr): UInt = {
        val result = Wire(UInt(PHRWidth.W))
        result := (Cat(phr.asUInt, phr.asUInt) >> (readPtr.value + 1.U))(PHRWidth - 1, 0)
        result
    }

    def applyUpdate(base: UInt, taken: Bool, lowBits: UInt, shiftBits: UInt): UInt = {
        val result = Wire(UInt(PHRWidth.W))
        when(taken) {
            result := Cat(base(PHRWidth - 1 - PHRShamt, PHRHashHighWidth),
                Cat(lowBits, shiftBits))
        }.otherwise {
            result := Cat(base(PHRWidth - 1, PHRHashHighWidth), lowBits)
        }
        result
    }

    val oldPhrValue = readLogical(ptr)
    val pendingPhrValue = Wire(UInt(PHRWidth.W))
    pendingPhrValue := oldPhrValue
    when(pendingValid) {
        pendingPhrValue := Mux(
            pendingTaken,
            Cat(oldPhrValue(PHRWidth - 1, PHRHashWidth), pendingBits),
            Cat(oldPhrValue(PHRWidth - 1, PHRHashHighWidth), pendingLowBits)
        )
    }

    def checkpointPhr(meta: PhrMeta): UInt = {
        // The delayed physical write may still target the live pointer.  Use
        // its logical bypass when a checkpoint refers to that same pointer.
        val raw = Wire(UInt(PHRWidth.W))
        raw := readLogical(meta.ptr)
        when (meta.ptr.asUInt === ptr.asUInt) {
            raw := pendingPhrValue
        }
        val result = Wire(UInt(PHRWidth.W))
        result := Cat(raw(PHRWidth - 1, PHRHashHighWidth), meta.phrLowBits)
        result
    }

    val s0_fire = io.s0_fire
    val s1_fire = io.s1_fire
    val s2_fire = io.s2_fire
    val s1_valid = io.s1Train.valid
    val s1_data = Wire(new PhrUpdate)
    s1_data.valid := s1_valid
    s1_data.cifPc := io.s1Train.cfiPc
    s1_data.phrMeta := io.phrMeta
    s1_data.prediction := DontCare
    s1_data.prediction.taken := io.s1Train.taken
    s1_data.prediction.target := io.s1Train.target

    val s1_hash = getPathHashComponents(io.s1Train.cfiPc, io.s1Train.target)
    val s1_shiftBits = s1_hash._1
    val s1_hashHigh = s1_hash._2
    val s1_update = getUpdatePtrs(s1_data, s1_hashHigh)

    val s2_override = io.train.s2.valid
    val s2_data = Wire(new PhrUpdate)
    s2_data.valid := s2_override
    s2_data.cifPc := io.train.s2.cifPc
    s2_data.phrMeta := io.train.s2.phrMeta
    s2_data.prediction := io.train.s2.prediction
    val s2_hash = getPathHashComponents(io.train.s2.cifPc, io.train.s2.prediction.target)
    val s2_shiftBits = s2_hash._1
    val s2_hashHigh = s2_hash._2
    val s2_update = getUpdatePtrs(s2_data, s2_hashHigh)

    val redirect = io.train.redirect.valid
    val redirect_data = Wire(new PhrUpdate)
    redirect_data.valid := redirect
    redirect_data.cifPc := io.train.redirect.bits.cfiPc
    redirect_data.phrMeta := io.train.redirect.bits.phrMeta
    redirect_data.prediction := DontCare
    redirect_data.prediction.taken := io.train.redirect.bits.taken
    redirect_data.prediction.target := io.train.redirect.bits.target
    val redirect_hash = getPathHashComponents(redirect_data.cifPc, redirect_data.prediction.target)
    val redirect_shiftBits = redirect_hash._1
    val redirect_hashHigh = redirect_hash._2
    val redirect_update = getUpdatePtrs(redirect_data, redirect_hashHigh)

    val s1CheckpointPhr = checkpointPhr(s1_data.phrMeta)
    val s2CheckpointPhr = checkpointPhr(s2_data.phrMeta)
    val redirectCheckpointPhr = checkpointPhr(redirect_data.phrMeta)

    val updateValid = redirect || s2_override || s1_valid
    val updateTaken = MuxCase(false.B, Seq(
        redirect -> redirect_data.prediction.taken,
        s2_override -> s2_data.prediction.taken,
        s1_valid -> s1_data.prediction.taken
    ))
    val updatePtr = MuxCase(ptr, Seq(
        redirect -> redirect_update.ptr,
        s2_override -> s2_update.ptr,
        s1_valid -> s1_update.ptr
    ))
    val updateLowBits = MuxCase(0.U(PHRHashHighWidth.W), Seq(
        redirect -> redirect_update.phrLowBits,
        s2_override -> s2_update.phrLowBits,
        s1_valid -> s1_update.phrLowBits
    ))
    val updateShiftBits = MuxCase(0.U(PHRShamt.W), Seq(
        redirect -> redirect_shiftBits,
        s2_override -> s2_shiftBits,
        s1_valid -> s1_shiftBits
    ))

    val updateBase = MuxCase(pendingPhrValue, Seq(
        redirect -> redirectCheckpointPhr,
        s2_override -> s2CheckpointPhr,
        s1_valid -> s1CheckpointPhr
    ))
    val s0Phr = Wire(UInt(PHRWidth.W))
    s0Phr := pendingPhrValue
    when(updateValid) {
        s0Phr := applyUpdate(updateBase, updateTaken, updateLowBits, updateShiftBits)
    }
    val s0Ptr = updatePtr
    ptr := updatePtr
    io.s0_phr := s0Phr

    // Checkpoint the selected post-update pointer and the exact s0 history.
    val s1_ptr = RegEnable(updatePtr, s0_fire)
    val s1_phrLowBits = RegEnable(s0Phr(PHRHashHighWidth - 1, 0), s0_fire)
    io.phrMeta.ptr := s1_ptr
    io.phrMeta.phrLowBits := s1_phrLowBits

    val s0FoldedPhr = Wire(new PhrFoldedHistories)
    if (phrParams.useFoldedHistory) {
        val currentFoldedPhr = RegInit(0.U.asTypeOf(new PhrFoldedHistories))
        val s1FoldedCheckpoint = RegEnable(
            s0FoldedPhr, 0.U.asTypeOf(new PhrFoldedHistories), s0_fire)
        val s2FoldedCheckpoint = RegEnable(
            s1FoldedCheckpoint, 0.U.asTypeOf(new PhrFoldedHistories), s1_fire)

        // Capture outgoing bits from the same logical history as the folds,
        // including pending writes and checkpoint low-bit restoration.
        // S1/S2 updates then need no pointer-based history read for folding.
        val s1OldestCheckpoint = RegEnable(
            oldestHistoryBits(s0Phr), 0.U.asTypeOf(new PhrOldestBits), s0_fire)
        val s2OldestCheckpoint = RegEnable(
            s1OldestCheckpoint, 0.U.asTypeOf(new PhrOldestBits), s1_fire)

        val s1Oldest = s1OldestCheckpoint
        val s2Oldest = s2OldestCheckpoint
        val redirectOldest = oldestHistoryBits(redirectCheckpointPhr)
        val s1FoldedUpdate = updateFoldedHistories(
            s1FoldedCheckpoint, s1Oldest, s1_data.prediction.taken,
            Cat(s1_hashHigh, s1_shiftBits))
        val s2FoldedUpdate = updateFoldedHistories(
            s2FoldedCheckpoint, s2Oldest, s2_data.prediction.taken,
            Cat(s2_hashHigh, s2_shiftBits))
        val redirectFoldedUpdate = updateFoldedHistories(
            foldHistories(redirectCheckpointPhr), redirectOldest,
            redirect_data.prediction.taken, Cat(redirect_hashHigh, redirect_shiftBits))

        s0FoldedPhr := MuxCase(currentFoldedPhr, Seq(
            redirect -> redirectFoldedUpdate,
            s2_override -> s2FoldedUpdate,
            s1_valid -> s1FoldedUpdate
        ))
        currentFoldedPhr := s0FoldedPhr
    } else {
        s0FoldedPhr := foldHistories(s0Phr)
    }
    io.s0_foldedPhr := s0FoldedPhr

    val s1UpdateWins = s1_valid && s1_data.prediction.taken && !s2_override && !redirect
    val s2UpdateWins = s2_override && !redirect
    pendingValid := s1UpdateWins || s2UpdateWins
    when(s2UpdateWins) {
        pendingTaken := s2_data.prediction.taken
        pendingLowBits := s2_update.phrLowBits
        pendingShiftBits := s2_shiftBits
    }.elsewhen(s1UpdateWins) {
        pendingTaken := true.B
        pendingLowBits := s1_update.phrLowBits
        pendingShiftBits := s1_shiftBits
    }

    // Complete the preceding update even when redirect arrives. A redirect
    // checkpoint may include that update; dropping it loses bits above the
    // redirect write window. The redirect writes last and wins any overlap.
    when(pendingValid) {
        when(pendingTaken) {
            for(i <- 0 until PHRHashWidth) {
                phr((ptr + (i + 1).U).value) := pendingBits(i)
            }
        }.otherwise {
            for(i <- 1 to PHRHashHighWidth) {
                phr((ptr + i.U).value) := pendingLowBits(i - 1)
            }
        }
    }
    when(redirect) {
        when(redirect_data.prediction.taken) {
            val bits = Cat(redirect_update.phrLowBits, redirect_shiftBits)
            for(i <- 0 until PHRHashWidth) {
                phr((redirect_update.ptr + (i + 1).U).value) := bits(i)
            }
        }.otherwise {
            for(i <- 1 to PHRHashHighWidth) {
                phr((redirect_update.ptr + i.U).value) := redirect_update.phrLowBits(i - 1)
            }
        }
    }

    val redirectTraceRecord = Wire(new PhrRedirectTrace)
    redirectTraceRecord.cfiPc := redirect_data.cifPc
    redirectTraceRecord.target := redirect_data.prediction.target
    redirectTraceRecord.taken := redirect_data.prediction.taken
    redirectTraceRecord.s1Valid := s1_valid
    redirectTraceRecord.s2Valid := s2_override
    redirectTraceRecord.ptrBefore := ptr.value
    redirectTraceRecord.checkpointPtr := redirect_data.phrMeta.ptr.value
    redirectTraceRecord.checkpointLowBits := redirect_data.phrMeta.phrLowBits
    redirectTraceRecord.restoredPtr := redirect_update.ptr.value
    redirectTraceRecord.restoredLowBits := redirect_update.phrLowBits
    redirectTraceRecord.hashLow := redirect_shiftBits
    redirectTraceRecord.hashHigh := redirect_hashHigh
    redirectTraceRecord.historyBefore := oldPhrValue(globalHistoryLength - 1, 0)
    redirectTraceRecord.historyAtCheckpoint := redirectCheckpointPhr(globalHistoryLength - 1, 0)
    redirectTraceRecord.historyAtRestoredPtr := readLogical(redirect_update.ptr)(globalHistoryLength - 1, 0)
    redirectTrace.log(redirectTraceRecord, redirect, "phr-redirect")(clock, reset)

    val postRedirectTraceRecord = Wire(new PhrPostRedirectTrace)
    postRedirectTraceRecord.cfiPc := RegNext(redirect_data.cifPc)
    postRedirectTraceRecord.expectedPtr := RegNext(redirect_update.ptr.value)
    postRedirectTraceRecord.actualPtr := ptr.value
    postRedirectTraceRecord.history := readLogical(ptr)(globalHistoryLength - 1, 0)
    postRedirectTrace.log(postRedirectTraceRecord, RegNext(redirect, false.B), "phr-post-redirect")(clock, reset)

    val bpuTrainData = Wire(new PhrUpdate)
    bpuTrainData := DontCare
    bpuTrainData.valid := io.train.bpuTrain.valid
    bpuTrainData.phrMeta := io.train.bpuTrain.bits.bpuTrainPhrMeta
    bpuTrainData.prediction.taken := io.train.bpuTrain.bits.bpuTraincfi.taken
    bpuTrainData.prediction.target := io.train.bpuTrain.bits.bpuTraincfi.target
    val bpuTrainCfiPc = fetchAlign(io.train.bpuTrain.bits.startPc) +
        (io.train.bpuTrain.bits.bpuTraincfi.position << 1.U)
    bpuTrainData.cifPc := bpuTrainCfiPc
    val bpuTrainHashHigh = getPathHashComponents(
        bpuTrainCfiPc, bpuTrainData.prediction.target)._2
    val bpuTrainUpdate = getUpdatePtrs(bpuTrainData, bpuTrainHashHigh)
    // Training uses the immutable checkpoint snapshot; live pending writes
    // belong to prediction state and must not alter an older FTQ entry.
    val bpuTrainPhr = checkpointPhr(bpuTrainData.phrMeta)

    val trainTraceRecord = Wire(new PhrTrainTrace)
    trainTraceRecord.startPc := io.train.bpuTrain.bits.startPc
    trainTraceRecord.cfiPosition := io.train.bpuTrain.bits.bpuTraincfi.position
    trainTraceRecord.target := io.train.bpuTrain.bits.bpuTraincfi.target
    trainTraceRecord.taken := io.train.bpuTrain.bits.bpuTraincfi.taken
    trainTraceRecord.checkpointPtr := bpuTrainData.phrMeta.ptr.value
    trainTraceRecord.updatedPtr := bpuTrainUpdate.ptr.value
    trainTraceRecord.historyAtCheckpoint := bpuTrainPhr(globalHistoryLength - 1, 0)
    trainTraceRecord.historyAtTrainLookup := bpuTrainPhr(globalHistoryLength - 1, 0)
    trainTraceRecord.historyAtUpdatedPtr := readLogical(bpuTrainUpdate.ptr)(globalHistoryLength - 1, 0)
    trainTrace.log(trainTraceRecord, io.train.bpuTrain.valid, "phr-train")(clock, reset)

    io.train_phr := bpuTrainPhr
    io.train_foldedPhr := foldHistories(bpuTrainPhr)
}
