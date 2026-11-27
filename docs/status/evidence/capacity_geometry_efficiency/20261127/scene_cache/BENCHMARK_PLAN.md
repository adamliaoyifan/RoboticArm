# Native full-scene IK cache replay acceptance

Product source: `4dc7b231`; baseline header from `4d6571200c663938f47903bb27e7f960d8e4f101`.
Both executables use the same committed replay harness, CMake Release flags,
installed G7 model/dependencies and KDL parameters. No Gazebo, live service,
scored product unit, frozen product edit or solver replacement.

## Workload and gate

`prepare_corpus.py` verifies stored and raw hashes, joins exact request IDs to
recorded responses, and pins 14,459 G7 requests in original case/request order.
The 19 requests without recorded responses are excluded and counted explicitly.
Targets, seeds, full scenes, model and per-request budgets remain unchanged.
Five pairs run sequentially; order alternates old/new, new/old across pairs.
Each fresh process is pinned to CPU 30. A run includes every request, including
invalid queries, solver misses and deadlines. No failed request is retried.

Pass requires all 144,590 response rows joined to their exact inputs; at least
20% reduction in median per-run total scene preparation; and median of per-run
request P95 no greater than baseline. Preparation includes lookup/eviction,
decode and construction. Request P95 includes the full service elapsed interval.
Solver outcomes are reported separately, with no byte-identical joint or success
rate claim for randomized KDL. This is a deterministic performance comparison
of this corpus, not an AND-based system reliability estimate.

Functional gate: 530/530 fixed-state fresh/cached collision parity; full-scene
world/ACM/state/attachment/TF/padding changes invalidate; a warm native IK request
still repeats collision/FK/limits; model/scene identity negatives refuse; eight
concurrent queries retain isolation. These controls passed before benchmarking.

Resource gate: each cached instance retains at most one native PlanningScene
and one decoded message; replacement releases the old instance before building.
Per-row process RSS, including actual native collision allocations, must remain
at most512MiB. Process virtual address space has a2GiB protective ceiling; total
wall time is bounded4h. RSS bounds are measured corpus-specific evidence, not a
claim that64MiB CDR implies64MiB native allocations.

## Capture

| Boundary | T1 | Failure | Retained payload | Window | Budget | Replay |
|---|---|---|---|---|---|---|
| Native IK | one response row/request: identity, joints, verdict, stages, timers, RSS/cache occupancy | mismatch, crash, timeout, threshold | immutable original request/scene/model archive plus exact output/log and manifest | failing request, adjacent rows, all prior rows retained | 256MiB new total | `run_benchmark.py` command array; use a new evidence directory |

Timer-boundary clarification from source review: request P95 uses the existing
native response `elapsed_s`, from handler entry through result computation.
Diagnostic JSON formatting, harness I/O and RPC transport are outside that timer
in both builds. The numeric gate and recorded samples are unchanged.

Manifest records binary/model/input SHA256, source revision/dirty state, argv,
CPU, each start/end, status, file hashes and all attempts. Inputs remain in the
protected G7 evidence directory; this directory pins them by full path and hash.
No original artifact is modified. Interrupted attempts remain durable and no
same-name retry can overwrite them. Failed test fixture1 is separately retained.
