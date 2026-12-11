package boom.fdip.ifu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.rocket.{TLBReq, TLBResp}
import boom.fdip.common._
import boom.fdip.util._
import boom.perf._

/*
1. s0阶段先从waylookup读出metadata，发出读数据请求
2. s1阶段接收数据，并查看数据是否miss
3. 如果miss发送miss请求，否则发送数据

TODO: 加入跨行取指
*/
class MainPipe(implicit p: Parameters) extends ICacheModule{
    val io = IO(new Bundle{
        val flush = Input(Bool())
        val fromFtq = Flipped(DecoupledIO(new FTQToMainPipeIO))
        val toIFU = DecoupledIO(new MainPipeToIFU)
        val wayLookupToMainPipe = Flipped(DecoupledIO(new WayLookupToMainPipe))

        val mainPipeDataReq = DecoupledIO(new MainPipeDataReq)
        val mainPipeDataResp = Flipped(ValidIO(new MainPipeDataResp))

        val mainPipeMissReq = DecoupledIO(new ICacheMissReq)
        val mainPipeMissResp = Flipped(ValidIO(new ICacheMissResp))
    })

    val s0_valid = io.fromFtq.valid && !io.flush && io.wayLookupToMainPipe.valid
    val s0_fire,s1_fire = Wire(Bool())
    val s0_ftqReq = WireInit(io.fromFtq.bits)
    val s0_wayLookupEntry = WireInit(io.wayLookupToMainPipe.bits.entry)
    val s0_wayMask = s0_wayLookupEntry.waymask
    val s0_vSetIdx = s0_wayLookupEntry.vSetIdx
    val s0_pTag = s0_wayLookupEntry.pTag
    // Fetch the aligned packet containing PC, not an unaligned PC+16B window.
    val s0_fetchBase = s0_ftqReq.fetch_pc &
        (~(fetchChunkBytes - 1).U(vaddrBitsExtended.W))
    val s0_fetchChunk = Wire(UInt(fetchChunkIdxBits.W))
    if (fetchChunksPerLine == 1) {
        s0_fetchChunk := 0.U
    } else {
        s0_fetchChunk := s0_fetchBase(
            log2Ceil(blockBytes) - 1, log2Ceil(fetchChunkBytes))
    }

    val s0_bankMask = Wire(UInt(numBanks.W))
    if (numBanks == 1) {
        s0_bankMask := 1.U
    } else {
        val firstBank = s0_fetchBase(
            log2Ceil(blockBytes) - 1, log2Ceil(dataBankBytes))
        val banksPerFetch = math.max(1, fetchChunkBytes / dataBankBytes)
        val baseMask = ((BigInt(1) << banksPerFetch) - 1).U(numBanks.W)
        s0_bankMask := (baseMask << firstBank)(numBanks - 1, 0)
    }
    val s1_ready = Wire(Bool())

    val s0_canIssue = io.mainPipeDataReq.ready &&s1_ready 

    io.fromFtq.ready := io.wayLookupToMainPipe.valid && !io.flush && s0_canIssue
    io.wayLookupToMainPipe.ready := io.fromFtq.valid && !io.flush && s0_canIssue

    s0_fire := s0_valid && s0_canIssue

    io.mainPipeDataReq.valid := s0_fire
    io.mainPipeDataReq.bits.vSetIdx := s0_vSetIdx
    io.mainPipeDataReq.bits.way := PriorityEncoder(s0_wayMask)
    io.mainPipeDataReq.bits.bankMask := s0_bankMask

    val s1_wayMask = RegEnable(s0_wayMask,s0_fire)
    val s1_vSetIdx = RegEnable(s0_vSetIdx,s0_fire)
    val s1_pTag = RegEnable(s0_pTag,s0_fire)
    val s1_fetchFault = RegEnable(s0_wayLookupEntry.fetchFault, s0_fire)
    val s1_valid = RegInit(false.B)
    val s1_fetchChunk = RegEnable(s0_fetchChunk, s0_fire)
    val s1_sramValid = RegNext(s0_fire)
    when(io.flush){
        s1_valid := false.B
    }.elsewhen(s0_fire){
        s1_valid := true.B
    }.elsewhen(s1_fire){
        s1_valid := false.B
    }

    val s1_hit = s1_wayMask.orR
    val s1_dataResp = WireInit(io.mainPipeDataResp.bits)
    val s1_waitMissResp = RegInit(false.B)
    val s1_missResp = WireInit(io.mainPipeMissResp.bits)
    val s1_missDataResp = Wire(new MainPipeDataResp)
    s1_missDataResp.data := s1_missResp.data
    val s1_missRespValid = WireInit(io.mainPipeMissResp.valid)
    // blkPaddr is already a block address (the byte offset is removed), so
    // remove only the set-index bits when comparing it with the stored tag.
    val s1_missRespHit = s1_missRespValid && s1_missResp.blkPaddr >> idxBits.U === s1_pTag && s1_missResp.vSetIdx === s1_vSetIdx
    
    val s1_finalHit = Mux(s1_missRespHit||s1_sramValid,s1_missRespHit || s1_hit,RegEnable(s1_missRespHit || s1_hit, s1_missRespHit||s1_sramValid))
    val s1_dataHold = RegEnable(
        Mux(s1_missRespHit, s1_missDataResp, s1_dataResp),
        s1_missRespHit || s1_sramValid)
    val s1_finalData = Mux(s1_missRespHit, s1_missDataResp,
        Mux(s1_sramValid, s1_dataResp, s1_dataHold))

    // Faulting lookups still retire in order; IFU receives the TLB exception.
    val s1_fetchFinish = s1_finalHit || s1_fetchFault
    // 取指令完成或者!s1_valid
    s1_ready := s1_fetchFinish && io.toIFU.ready || !s1_valid

    // Keep the request retryable until the miss unit actually accepts it.
    // Setting this state merely because a lookup is a miss can permanently
    // drop a demand when all MSHRs are temporarily busy. A response from a
    // different line must not clear the pending state.
    val s1_retire = s1_valid && s1_fetchFinish && io.toIFU.ready
    when(io.flush){
        s1_waitMissResp := false.B
    }.elsewhen(s1_missRespHit || s1_retire){
        s1_waitMissResp := false.B
    }.elsewhen(io.mainPipeMissReq.fire){
        s1_waitMissResp := true.B
    }



    io.mainPipeMissReq.valid := s1_valid && !s1_fetchFault && !s1_finalHit && !s1_waitMissResp
    io.mainPipeMissReq.bits.blkPaddr := Cat(s1_pTag,s1_vSetIdx)
    io.mainPipeMissReq.bits.way := PriorityEncoder(s1_wayMask)
    io.mainPipeMissReq.bits.vSetIdx := s1_vSetIdx


    io.toIFU.valid := s1_valid && s1_fetchFinish
    io.toIFU.bits.data := Mux(s1_fetchFault, 0.U, s1_finalData.data)
    io.toIFU.bits.fetchChunk := s1_fetchChunk

    s1_fire := s1_valid && s1_fetchFinish && io.toIFU.ready
    dontTouch(s1_fire)

    // The main pipeline consumes WayLookup entries. These exclusive causes
    // explain why a full WayLookup cannot drain to IFU.
    XSPerfSeqAccumulate("icache_main_s0", io.fromFtq.valid && !io.flush, Seq(
        ("fire", s0_fire),
        ("wait_waylookup", !io.wayLookupToMainPipe.valid),
        ("wait_s1", io.wayLookupToMainPipe.valid && !s1_ready),
        ("wait_data_port", io.wayLookupToMainPipe.valid && s1_ready &&
            !io.mainPipeDataReq.ready)
    ))
    XSPerfSeqAccumulate("icache_main_s1", s1_valid && !io.flush, Seq(
        ("advance", s1_fire),
        ("wait_refill", !s1_fetchFinish),
        ("wait_ifu", s1_fetchFinish && !io.toIFU.ready)
    ))
}
