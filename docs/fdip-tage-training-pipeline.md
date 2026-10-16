# FDIP TAGE training pipeline

Training accepts one committed block per cycle through two stages:

- T0 reconstructs the lookup history, computes table hashes and complete
  provider lookup keys (including BTB position), and chooses allocation
  table/way. The pipeline captures these results with metadata and CFI.
- T1 matches the current training write bypass, selects the newest counter
  and useful state, computes updates and writes SRAM. Trace records and
  training performance counters use this same T1 request.

This adds one cycle of training latency and retains one request per cycle.
Prediction and BTB training do not acquire an additional pipeline stage.
The PHR checkpoint is consumed in T0 rather than reading a delayed pointer
from the live history ring.

Keep the state lookup after the pipeline register: consecutive updates to
one entry must observe counter 4 -> 5 -> 6. SRAM accepted writes and the
training bypass update occur at the same edge. Bubbles advance the valid
bit without repeating writes. Reset clears the valid bit.

## Validation

On the 2026-10-16 working tree, Scala compilation, TageUsefulBypassCheck,
TageIndexWidthCheck, and FDIPMegaBoomV3Config TSMC28 strict macro mapping
passed. Checks cover consecutive updates, bubbles, request identity,
reset, saturation, allocation, ways, useful aging and rejected writes.
Emitted RTL contains the T1 key/hash/metadata registers and retains the
training bypass while disabling TAGE SRAM read/write forwarding.

TagePredictionPipelineCheck currently fails its nonconditional-provider
valid assertion. The working tree exposes raw registered TAGE hits and
applies branch-type selection in BranchPredictor, while this test still
expects internal conditional gating. The same failure was reproduced
using the predictor snapshot from before the training pipeline change.
This test is not reported as passing.

Evidence is under the parent workspace's
analysis/tage-train-pipeline-20261016/. No full-core workload or new DC
run was performed for this training pipeline change.
