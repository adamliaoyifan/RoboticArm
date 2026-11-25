# Current-policy capacity implementation and engineering verification

Status: implementation and one engineering full cycle completed; independent
generation2 acceptance and capacity measurement pending. This is not a capacity
claim. Historical verdicts are unchanged.

## Implemented

- e42e8c75: versioned entry policy permits planning on a valid measured partial
  map; all unknown/occupied, placement, full-arm, release and retreat gates remain.
  Strict v1 is retained. Complete-box accounting now requires the final return.
- c77576f1: per-box JSONL/CSV, measured dimensions and exact preparation/execution
  joins; a read-only capacity reducer over the existing serial campaign owner.
- a23276eb: observed timing failure repaired with unique native IK wire IDs and
  explicit caller terminals. Historical ambiguous/missing records remain partial.
  Caller timeout is distinct from native completion. Capacity report refuses
  complete timing claims when the underlying report is partial.
- 55b1f13f: CLI help aligned with the two survey policies.

No geometry, support, clearance, release gap, velocity/acceleration, global
prepare/execute budget or candidate-ranking parameter was changed. There is no
model-derived free declaration or carry-failure exploration.

## Engineering generation1: one actual cycle

Frozen c77576f1 in `/home/adamliao/.cache/elfin-capacity-20261125`.
`engineering/coverage1/manifest.json`: FULL_CYCLE_PASS, capture_complete=true,
missing=[], residuals_after=[]. Driver completed exactly one cycle, including
physical attachment/release confirmation, retreat, post-place observation and
return. Exact native whole-chain certification was all_valid=true before motion.
Pre/post7054 hashes matched. One fresh rehearsal34.65s, one coverage1, no rerun.

| Measured quantity | Seconds / value | Meaning |
|---|---:|---|
| Run interval | 598.799 | Includes startup, entry, product and teardown |
| Box cycle | 504.022 | Spawn through next-ready return |
| Prepare stage | 173.410 | Driver stage including boundary overhead |
| Exact Prepare RPC | 171.367 | Recorded request to response |
| First certified solution | 101.713 | Relative to Prepare request |
| Improvement window | 68.666 | Recorded first solution to search-finished |
| Carry search intervals | 148.444 | Sum of recorded carry_connection calls; not execution |
| Time parameterization | 0.183 | Recorded parameterization interval |
| Execute | 250.364 | Full execution including verification/observation |
| Carry trajectory plan / actual | 98.368 / 98.464 | Motion leg3, dispatch-to-terminal actual |
| Return to pickup | 77.029 | Required before complete-cycle count increments |
| Box unattributed interval | 0.542 | Cycle minus stage interval union |
| Median sampled RTF | 0.99957 | 522 resource samples, not a population statistic |

Measured box dimensions:0.495363×0.365700×0.247144m. The first preparation map
retained10,729 unknown active cells, with518,124 free and4,847 occupied cells;
no unknown clearing was needed to find and execute this route. LiDAR evidence
audit passed. These map counts are not usable centre counts or capacity.

Preparation returned a certified incumbent with floor search incomplete and
BRANCH_CAP:4 native attempts/8 branch attempts; it did not assert a full floor.
Execution-stage carry interval109.54s includes the98.464s actual movement and
other boundary work. Category sums overlap; do not add them to reconstruct run
time. See timing02 for union accounting and residuals.

The optional physics-reference collector and optional detector-input capture
were not enabled in this engineering invocation. Native execution/attachment
receipts and standard sensor/runtime capture support its scoped full-cycle
result; independent layout/reference and selected-input acceptance belong to
generation2, whose commands explicitly enable both collectors.

## Timing defect and preserved evidence

The first timing CLI invocation failed on duplicate Atlas ID `atlas-ik:5`.
Each candidate reset that local counter; a prior expired call had no response
record. New reduction uses the archived request's scene/model/snapshot identity
and does not overwrite pending calls. Rejudgment `coverage1_timing02.json`
recovers the full box ledger, but retains exactly one missing native response
and caller terminal (`00048.cdr.gz`), so overall timing is partial. No historical
duration or response was fabricated. Future calls record a unique suffix and
caller completion even when native completion is unobserved.

## Generation2 verification

Product `55b1f13f677c8ebfe023a5fcbd09f87a0a752070`, isolated
`/home/adamliao/.cache/elfin-capacity-20261125-g2`:

- production build15 packages, exit0, no concurrent source changes;
- installed regression395 exact cases, failures/errors/skips0;143 loaded
  product modules from this install, no source leakage;
- install300/300; native whole-chain safety3/3; native IK winding1/1;
- focused recording/report controls29/29; dispatch official-CLI controls14/14;
- fresh non-scored rehearsal STARTUP_READY34.46s, zero residuals;
- concrete dispatch bundle protects7069 files, SHA256
  `d5c30959a9c67a8162db19e428f207f7796c61136d308176183d3be9b7dab366`.

Engineering tool errors are retained, not silently retried as product runs:
earlier source-test environment/fixture failures, one incorrect install-check
CLI invocation, and an unissued freeze draft with invalid rehearsal option
names. The draft was archived under `engineering/g2/freeze_attempt01` before
correcting the CLI; it started no node and had no release/product unit. The
final freeze was checked against actual command parsers and a
fresh rehearsal. No failed live product case was rerun.

## Remaining objectives

| Objective | Current status | Required next evidence |
|---|---|---|
| O1 entry policy | implemented; partial map used in engineering full cycle | generation2 independent validation |
| O2 perception/map | observed-only+RGB-D/LiDAR functioning for one cycle | per-box selected inputs, persistence and conflict handling in sequence |
| O3 planning | full-chain witness and execution obtained | three-box/mixed feasibility, current-policy bounded search outcomes |
| O4 physical closure | one cycle through return demonstrated | exact same-generation reference-backed single/three-box and persistent seeds |
| O5 timing | export/reducer implemented; discovered native hole repaired | generation2 complete timing, resource and physical-layout evidence |
| O6 acceptance | build/offline/native/rehearsal pass; concrete read-only dispatch | independent offline audit and reviews release, then functional gates |
| O7 capacity | not_evaluated | three continuous prefixes≤30, measured stop reasons and per-box ledgers |

`dispatch/CONTRACT.md` and `dispatch/dispatch_bundle.json` contain the executable
single→original3→seed0/1/2 ladder. Reviews must bind Claude's fresh offline audit
and rehearsal before live. The implementer has not generated that release.
Maximum/minimum/median capacity remain not_evaluated until actual seed evidence.

## Evidence pointers

- `engineering/checks/freeze_post01.json`, `engineering/coverage1_execution.json`
- `engineering/coverage1/`, `engineering/coverage1_timing02.json`, `engineering/coverage1_boxes02/`
- `engineering/g2/build_final/manifest.json`, `engineering/g2/installed01/`
- `engineering/g2/checks/`, `engineering/g2/native01/`, `engineering/g2/native_ik/`
- `engineering/g2/gate_controls02/`, `engineering/g2/rehearsal/`
- `dispatch/CONTRACT.md`, `dispatch/dispatch_bundle.json`
