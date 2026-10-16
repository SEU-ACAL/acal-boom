package boom.fdip.ifu.bpd.l1btb

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

import boom.fdip.common._
import boom.fdip.util._
import boom.fdip.ifu._
import boom.fdip.ifu.bpd.l1btb.BoomL1BTBParams
import boom.fdip.ifu.bpd.ubtb.BoomFAMicroBTBParams
import boom.fdip.ifu.bpd.tage.BoomTageParams
/** Configuration owned by the FDIP level-1 BTB predictor. */
case class BoomL1BTBParams(
  nSets: Int = 256,
  nWays: Int = 4,
  offsetSz: Int = 20,
  writeBypassEntries: Int = 4,
  counterSRAMFold: Int = 4
) {
  require(writeBypassEntries > 0, "BTB write bypass must retain at least one write event")
  require(counterSRAMFold > 0 && isPow2(counterSRAMFold),
    "BTB counter SRAM fold must be a power of two")
  require(nSets % counterSRAMFold == 0,
    "BTB set count must be divisible by the counter SRAM fold")
}

trait HasL1BtbParameters extends boom.fdip.ifu.bpd.HasBpdParameters {
  def l1BtbParams: BoomL1BTBParams = l1btbParameters
  def L1BtbWays: Int = l1BtbParams.nWays
  def L1BtbSets: Int = l1BtbParams.nSets
  def L1BtbOffsetWidth: Int = l1BtbParams.offsetSz
  def L1BtbTagWidth: Int = vaddrBitsExtended - log2Ceil(L1BtbSets) - log2Ceil(fetchBytes) - 1
}
