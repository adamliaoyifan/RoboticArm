"""Render the completed O4 evidence without converting a pending gate into pass."""
from pathlib import Path
import json
import statistics

OUT = Path(__file__).resolve().parent
benchmark = json.loads((OUT / 'benchmark_manifest.json').read_text())
summary = json.loads((OUT / 'benchmark_summary.json').read_text())
parity = json.loads((OUT / 'corpus_collision_parity_manifest.json').read_text())
controls = json.loads((OUT / 'functional_controls_summary.json').read_text())
pause = json.loads((OUT / 'build_pause.json').read_text())
assert benchmark['capture_complete'] and parity['capture_complete'] and controls['capture_complete']
passed = benchmark['pass_gate'] and parity['pass_gate'] and controls['pass_gate']
old = [run['metrics'] for run in benchmark['runs'] if run['mode'] == 'old']
new = [run['metrics'] for run in benchmark['runs'] if run['mode'] == 'new']
table = ['| Pair | Old preparation (s) | New preparation (s) | Old request P95 (s) | New request P95 (s) |',
         '|---|---:|---:|---:|---:|']
for pair in range(1, 6):
    a = next(run['metrics'] for run in benchmark['runs'] if run['pair'] == pair and run['mode'] == 'old')
    b = next(run['metrics'] for run in benchmark['runs'] if run['pair'] == pair and run['mode'] == 'new')
    table.append(f"| {pair} | {a['preparation_total_s']:.6f} | {b['preparation_total_s']:.6f} | {a['request_p95_s']:.9f} | {b['request_p95_s']:.9f} |")
old_resource, new_resource = summary['resource']['old'], summary['resource']['new']
changes = sum(14459 - pair['same_success_boolean'] for pair in summary['pairs'])
joints = sum(pair['different_success_joints'] for pair in summary['pairs'])
text = f"""# O4 native full-scene reuse evidence

Result: **{'PASS' if passed else 'FAIL'}** for the offline O4 gate. This does not establish live
capacity, a physical packing maximum, or improved end-to-end success probability.

## Implementation and identity

Product change `4dc7b23101b96751338c0080ab6f733c7748a76d`; corpus collision
test supplement `2ab1b883`. Baseline header
`4d6571200c663938f47903bb27e7f960d8e4f101`. Full-scene identity is exact CDR
equality under the same immutable loaded RobotModel. One entry owns the decoded
message and native PlanningScene; eviction releases it before replacement.
The complete query serializes KDL/collision access and copies its own RobotState
and ACM. A hit skips only scene decode/construction, preserving all existing
limits, collision and final FK checks. No target or reachability result is cached.

`source_identity.json` records the originally compiled source/test identities;
`product_source_identity.json` binds the four runtime files and the CMake product
prefix. The supplemental commit changes only a test target and test source.
`benchmark_manifest.json` pins both unchanged executable hashes, model parameters,
input manifests, argv, CPU affinity, machine, source revisions and dirty context.
The frozen G7 installation supplied read-only dependencies; separate Release
build directories were used and no Gazebo or live service was started.

## Workload and performance

Each of five alternating old/new pairs processes all **14,459** response-backed
G7 requests: original3 4,652; seed0 3,069; seed1 2,847; seed2 3,891. The original
targets, seeds, scenes and budgets are preserved. Nineteen historical requests
without archived responses are explicitly excluded (10/2/1/6), with no imputation.
The harness verifies every raw request SHA before deserializing and passing it
unchanged to the native implementation. Every output row is joined by index,
request ID and scene identity. Total: **144,590** native responses, no retry.

{chr(10).join(table)}

Median total scene preparation: old **{statistics.median(row['preparation_total_s'] for row in old):.6f}s**,
new **{statistics.median(row['preparation_total_s'] for row in new):.6f}s**;
reduction **{100 * summary['median_preparation_reduction']:.3f}%** (required ≥20%).
Preparation sums lookup/eviction, decode and construction. Median per-run request
P95 ratio new/old is **{summary['median_request_p95_ratio']:.6f}** (required ≤1).
P95 uses sorted response `elapsed_s` samples at index
`min(N-1, int(.95*N))`, including every request. This existing native timer runs
from handler entry through result computation; diagnostic JSON formatting,
harness I/O and RPC transport are outside it in both builds. These are measured
native elapsed intervals on CPU30, not whole-loop speedups.

As a secondary descriptive metric, median summed native request elapsed is
old **{statistics.median(row['request_total_s'] for row in old):.6f}s**, new
**{statistics.median(row['request_total_s'] for row in new):.6f}s**. This is distinct
from the scene-preparation gate and does not measure the live pipeline.

The coordinator was stopped during pair2_old while its native child continued
uninterrupted. After all 14,459 outputs were durable, root used the build window.
`build_pause.json` records the boundary and resume. Pair2_old coordinator wall
time includes that pause; no coordinator wall time enters the performance gate.
Native timers and both binaries remained unchanged throughout all five pairs.
The native-idle build window was **{pause['native_idle_build_window_s']:.3f}s**;
the coordinator's total observed stop was
**{pause['scheduler_stop_observed_duration_s']:.3f}s**, including the tail of the
uninterrupted native run.

Across the five pairs, **{changes}** matched requests changed the success boolean;
**{joints}** successful old/new pairs returned different joint arrays. Full reason
transitions and per-case outcomes are retained in `benchmark_summary.json`.
Randomized solver outcomes are reported separately and are not a byte-identical
joint-vector acceptance gate or a claimed reliability improvement.

## Functional and resource checks

`native_controls.log`: **530/530** fixed-state fresh/cached collision comparisons,
with cold/warm reuse, world/ACM/state/attachment/fixed-TF/padding invalidation,
model refusal, invalid replacement eviction, query isolation and 100-scene churn.
`service_controls_final.jsonl`: all 10 controls pass, including real S20/KDL
cold/warm positive IK, changed target/seed, warm limits/model/scene-identity
negatives, cold/warm collision negatives, recovery after eviction and 8 concurrent
queries. A warm collision negative still performs collision checks.

The eight concurrent controls call the native class directly with 10s budgets;
they test isolation and do not cover a budget expiring while queued or prove a
strict queue deadline. Production has one SnapshotToolIK instance, two services
in the default callback group and `rclcpp::spin(node)`, so it does not execute
these handlers concurrently. Lock waiting is charged to elapsed time, but an
expired queued direct caller can still prepare a scene after acquiring the lock.
The existing consumer rejects responses whose elapsed time exceeds their budget,
and abandons overdue work while retaining the pending future. This is rejection
of late results, not proof of a hard native return-time bound. A future parallel
entry needs a synchronized holder/short-budget waiter control before changing
that scheduling contract; this campaign does not modify it.

`corpus_collision_parity.jsonl`: **{parity['count']:,}/{parity['count']:,}** original
seed states compared, **{parity['mismatches']}** mismatches, **{parity['collision_count']:,}**
colliding and **{parity['clear_count']:,}** clear. Each baseline scene is independently
decoded/constructed from the original request. Both paths apply the full scene
ACM and the exact seed. This covers archived seed states, not all possible joint
states. Corpus outcome-class coverage is collision=
`{parity['outcome_class_coverage']['collision']}`, clear=
`{parity['outcome_class_coverage']['clear']}`; both classes are also required by
the separate native fixtures. Input/output identities, binary/source SHA and
command are in `corpus_collision_parity_manifest.json`.

Maximum per-request completion RSS sample: old **{old_resource['rss_peak_bytes'] / 1024**2:.3f}MiB**,
new **{new_resource['rss_peak_bytes'] / 1024**2:.3f}MiB** (required ≤512MiB).
All five new runs retain at most **{new_resource['retained_native_scenes_max']}** native scene;
**{new_resource['cache_hits']:,}** hits in **{new_resource['rows']:,}** requests.
The supplemental collision process, which holds both baseline and cached scenes,
has `/usr/bin/time -v` peak RSS **{parity['rss_peak_bytes'] / 1024**2:.3f}MiB**.
All native replay children have a 2GiB virtual-address-space ceiling. Single-entry
ownership is a structural bound; RSS is measured for this workload. The existing
64MiB CDR limit is not presented as a 64MiB native allocation bound or a universal
memory proof for every legal input.

## Preserved failed preparations and replay

The first synthetic transform fixture reversed MoveIt's fixed-transform
convention; both baseline and candidate rejected it. Source/log/manifest were
preserved before fixing the fixture. The first scheduler helper observed
SIGSTOP before the asynchronous signal was visible; its failure is retained,
and no native process was interrupted. The first corpus configure used a relative
source path through a wrapper that changes cwd, selecting frozen G7 CMake;
the missing target log is retained, then absolute source paths were used in a
new isolated build directory. These occurred outside the five timed native
attempts and did not consume a scored live product unit.

Replay procedures: `prepare_corpus.py`, `run_benchmark.py`,
`analyze_benchmark.py`, `run_corpus_collision_parity.py`. Use a new evidence
directory for a new attempt; runners refuse to overwrite raw outputs. Original
G7 request archives remain pinned by path, stored SHA and raw SHA in `corpus.jsonl`.
All raw native responses, stderr logs, controls and manifests remain durable here.
`final_identity_check.json` records the final source, frozen binary, input,
raw-output and control bindings; the separate engineering audit recomputes all
gates independently.
"""
(OUT / 'REPORT.md').write_text(text)
print('wrote REPORT.md; pass_gate=', passed)
