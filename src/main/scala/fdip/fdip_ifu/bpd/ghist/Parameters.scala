package boom.fdip.ifu.bpd

import boom.fdip.ifu.bpd.l1btb.BoomL1BTBParams
import boom.fdip.ifu.bpd.ras.BoomRasParams
import boom.fdip.ifu.bpd.tage.BoomTageParams
import boom.fdip.ifu.bpd.ubtb.BoomFAMicroBTBParams
import chisel3.util.log2Ceil


/** Configuration owned by the FDIP PHR predictor. */
case class BoomPHRParams(
  Shamt: Int = 2,
  HashWidth: Int = 12,
  HashHighWidth: Int = 10,
  useFoldedHistory: Boolean = false
) {
  require(Shamt > 0 && HashHighWidth > 0 && HashWidth == Shamt + HashHighWidth)
}

case class FoldedHistoryInfo(historyLength: Int, foldedWidth: Int) {
  require(historyLength > 0 && foldedWidth > 0)
}

trait HasPhrParameters extends boom.fdip.ifu.bpd.HasBpdParameters
    with boom.fdip.common.HasBoomCoreParameters {
  def phrParameters: BoomPHRParams = bpdParameters.phr
  def phrParams: BoomPHRParams = phrParameters
  def PHRShamt: Int = phrParams.Shamt
  def PHRHashWidth: Int = phrParams.HashWidth
  def PHRHashHighWidth: Int = phrParams.HashHighWidth
  //protect PHR
  def PHRWidth:Int = globalHistoryLength + PHRShamt * ftqSz
  def PHRPtrWidth:Int = log2Ceil(PHRWidth)
  def foldedHistoryInfos: Seq[FoldedHistoryInfo] = tageParameters.tableInfo.flatMap {
    case (rows, length, tagWidth) =>
      require(length <= globalHistoryLength && tagWidth > 1 && rows > 1)
      Seq(log2Ceil(rows), tagWidth, tagWidth - 1).map(FoldedHistoryInfo(length, _))
  }.distinct.sortBy(info => (info.historyLength, info.foldedWidth))
  def foldedHistoryLengths: Seq[Int] = foldedHistoryInfos.map(_.historyLength).distinct
}
