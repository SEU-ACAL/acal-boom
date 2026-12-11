package boom.fdip.ifu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters

import boom.fdip.common._
import boom.fdip.util._
import boom.fdip.ifu._

/** Configuration owned by the fully-associative micro-BTB predictor. */
case class BoomFAMicroBTBParams(
  nEntries: Int = 16,
  offsetSz: Int = 13
)

trait HasICacheParameters extends HasBoomFrontendParameters with HasBoomCoreParameters {
  def blockBytes: Int = cacheParams.blockBytes
  def nSetsBits: Int = log2Ceil(nSets)
  def nWaysBits: Int = log2Ceil(nWays)
  def WayLookupEntrySz: Int = 16

  def numBanks: Int = boomParams.numICacheBanks
  def dataBankBytes: Int = blockBytes / numBanks
  def bankBits: Int = dataBankBytes * 8

  def fetchChunkBytes: Int = cacheParams.fetchBytes
  def fetchChunkBits: Int = fetchChunkBytes * 8
  def fetchChunksPerLine: Int = blockBytes / fetchChunkBytes
  def fetchChunkIdxBits: Int = math.max(1, log2Ceil(fetchChunksPerLine))

  require(Set(1, 2, 4, 8).contains(numBanks))
  require(blockBytes > 0 && isPow2(blockBytes))
  require(fetchChunkBytes > 0 && isPow2(fetchChunkBytes))
  require(blockBytes % numBanks == 0)
  require(blockBytes >= fetchChunkBytes && blockBytes % fetchChunkBytes == 0)
}
