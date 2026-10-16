# FDIP BPU folded SRAM

`boom.fdip.util.FoldedSyncReadMem` packs ways and several logical rows into
one physical synchronous SRAM word. It uses a masked `SyncReadMem` with one
read port and one write port. It follows the address-folding approach of
XiangShan's `utility.sram.FoldedSRAMTemplate`, while retaining BOOM's valid
interface and existing memory replacement flow.

## Address and mask layout

For an entry type `gen`, logical depth `set`, `way` fields per logical row and
folding factor `fold`:

```text
physical depth = set / fold
physical width = gen.getWidth * way * fold
physical address = logical address >> log2(fold)
slot = logical address[log2(fold)-1:0]
field index = slot * way + logical way
```

The low read-address bits are registered with the read enable. They select the
requested slot from the SRAM output one cycle later. Writes replicate the
logical data across slots and enable only the requested slot's selected ways.
Several ways may be updated in the same cycle; the mask is not one-hot.

Each physical mask bit controls a complete `gen` field. Bundle fields are
flattened into a UInt before storage, so a TAGE entry remains one 14-bit mask
segment. Unwritten ways and slots are preserved without read-modify-write.

## Default FDIP layout

| Array | Physical depth × width | Instances | Mask granularity |
| --- | --- | ---: | ---: |
| L1BTB entries | 256 × 57 | 4 | Whole entry |
| L1BTB counters | 64 × 32 | 1 | 2 bits |
| TAGE T0–T4 entries | 512 × 28 | 5 | 14 bits |
| TAGE T5 entries | 1024 × 28 | 1 | 14 bits |
| TAGE T0–T4 useful | 64 × 32 | 5 | 2 bits |
| TAGE T5 useful | 128 × 32 | 1 | 2 bits |

The BPU's synchronous storage becomes 17 instances instead of 32, with the
same 21.375 KiB logical capacity. `BoomL1BTBParams.counterSRAMFold` defaults to
4; `BoomTageParams.usefulSRAMFold` defaults to 8. A value of 1 disables row
folding while preserving way packing. Folding factors must be powers of two
and divide the corresponding logical depth.

Each history table keeps its own read and write addresses. The two ways of
one TAGE table must share their read address and valid; assertions check this
existing caller contract. The logical hash, metadata and training bypass
keys remain unchanged.

## Read/write collisions and macro mapping

With `readWriteBypass = true` (the default), a concurrent read and write to the same logical row returns the new data for
written ways. The wrapper registers the write data and a per-way collision
mask alongside the read request, then forwards those ways in the response
cycle. Unwritten ways use the SRAM output. A write to another folded slot in
the same physical word does not forward into the requested slot.

TAGE main entries and useful counters explicitly use `readWriteBypass = false`.
Their response comes directly from the SRAM and folded-slot selection, without
collision comparators, forwarding registers or a forwarding mux. The value of
a field read and written in the same cycle is unspecified (`SyncReadMem.Undefined`);
a later read sees the write. L1BTB counters retain the default forwarding. TAGE's
separate `ctrWriteBypass` training state remains enabled.

With forwarding enabled, the memory is declared `SyncReadMem.ReadFirst`. The
physical macro must preserve valid read data for **all unwritten fields**
during a same-physical-word masked write. A deterministic read-first macro
such as the documented UHDDPSRAM A-read/B-write configuration is a candidate.
A macro that corrupts the entire word during concurrent access cannot be
used just by enabling this wrapper's forwarding. The existing 2PRF collision
constraints therefore still need a separate solution if that compiler is
selected. The logical response is write-first because of the wrapper's
per-way forwarding, regardless of whether written macro fields read old or
new data. With forwarding disabled, the wrapper does not define the read
value of written fields on a collision; it still requires unwritten fields
to remain valid. In firtool 1.75.0's native simulation model the read address
is registered and the array is read combinationally, so colliding fields may
show the new data even when the FIRRTL memory was marked read-first. Tests
therefore check noncolliding fields and subsequent reads, without assigning
a read-first or write-first contract to the disabled mode.

`mems.conf` describes geometry, ports and masks, but does not carry this full
collision contract. The technology wrapper and its macro simulation must
verify it explicitly. TSMC BWEB is bit-granular and active low; expand each
logical field mask into the appropriate bits and preserve its polarity.
Check the final mapped instances to ensure mask handling has not split the
array back into narrow macros.

## Reset and useful aging

The SRAM wrapper has no automatic array reset. L1BTB keeps its existing
resettable valid registers. TAGE continues to clear one logical row per cycle
through the normal write port, with a mask covering both ways in that slot.
All other folded slots are preserved until their own clear cycle.

Main entries and useful counters remain separate arrays: useful aging can
write its clear index while a main entry update writes a different index in
the same cycle. `writeEntryAccepted`, `writeUsefulAccepted`, `clearUseful` and
the training write-bypass invalidation retain their original logical-row
meaning. The fold does not shorten the reset or aging sweep.

## Checks

From the Chipyard `soc-generator` directory, with Java 17 and Verilator 5.028:

```sh
sbt 'boom/Test/runMain boom.fdip.util.FoldedSyncReadMemCheck /tmp/fdip-folded-sram-rtl'
sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TagePackedSRAMCheck'
sbt 'boom/Test/runMain boom.fdip.ifu.bpd.l1btb.L1BtbMetaTrainCheck /tmp/fdip-packed-btb-rtl'
sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TageUsefulBypassCheck'
sbt 'boom/Test/runMain boom.fdip.ifu.bpd.tage.TageIndexWidthCheck'
```

The memory check exercises every slot and way, partial/multiple/all-zero write
masks, bubbles, back-to-back reads, independent read/write addresses and
same-logical-row/same-physical-word collisions. It checks the emitted memory
depth, width, mask granularity and 1R1W port count. The TAGE check verifies
entry Bundle round trips, complete reset and useful aging with a simultaneous
main-table write to another address. Existing predictor checks cover metadata
training, bypass identity and mixed 512/1024/2048-row index widths.

These checks do not establish hard-macro timing, area, power or full-core
benchmark performance. Real 1R1W macros and their MDF/technology bindings are
a separate integration step.
