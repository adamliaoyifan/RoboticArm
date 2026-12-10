# Track 1 client reuse — not accepted

Status: **blocked at unchanged G2-T1**. Scored candidate `605cfafd40b449a4d2ec4eef8a07d54901b14df6` failed. The later binding correctness repair and frontier input reuse have installed controls only and is not performance-qualified. T2 has not started; no acceptance or execution authorization is claimed.

Authority: `PLANNING_TRACK1_TRACK2_NO_ATLAS_20261210.md`, original plan commit `eb5caf75940af97d1133139c5a11cfdab3b1af9a`; product baseline `2a072a35`. Worktree: `/tmp/elfin-planning-demand-v2`, branch `perf/planning-demand-digests-20261210`.

## Authorized wire amendment

The user approved replacing whole-request CDR padding-byte equality with exact deserialized scene_cdr bytes/length/SHA-256 and complete request-field identity, including float sign and array order. Independent array buffers remain required. Actual certificate identity remains `sha256(raw_request + raw_response)`; capture boundaries are unchanged. `wire01/` retains its original failure and all 60 diagnostic samples. The original wire-only manifest is retained as `wire_manifest_original.json`. No other acceptance threshold was relaxed.

## Implemented scope

- WP-1.1: independent `array('B')` scene buffers in connection, IK and view transport.
- WP-1.2: request-owned compact immutable scene images, complete raw-byte keys, exact mutable-scene semantic checks and independently reconstructed readers. Internally built phase scenes are serialized and frozen together, so a caller cannot supply an unrelated raw/message pair. SharedPhasePort uses private templates instead of a ROS serialization/deserialization round trip. ACM validation checks the reset fixed point without cloning the matrix. All retained cache roots remain charged by existing session accounting. Private pickle images are created only in process; external wire/archive inputs still use ROS CDR.
- WP-1.3: complete private binding comparison bytes and occupied-cell scalar arithmetic preserving work events and candidate bits/order. The post-score repair catches signed-zero policy changes and NumPy origin changes hidden by repr precision.
- WP-1.4: retained baseline EventMemory's safe unchanged-root shortcut. No unproved rescan skipping, 2 GiB cap change or eviction change.

## Installed controls and failure prevention

Latest installed suite: **264 passed, 0 failed** (`installed12.log/xml`, `origins12.json`). Source controls for the binding repair: 62 passed. The previous installed implementation failed all three new origin-ULP/margin-sign/release-gap-sign controls (`binding_negative01.*`); those failures remain intact. This repair was made after attempt03 ended and has not been scored.

Fixed native witnesses: 15 archived failure/success cases qualified against the frozen B0 nodes, with zero verdict differences. Those unchanged B0 native bytes are pinned in T1 after each isolated build; reuse is explicit, not a claim that a new native algorithm was tested. `native_pin05.json` records the latest pin.

Readiness01's inherited-thread affinity failure is preserved. Readiness02–06 passed after taskset at process creation; all owned children exited. The last scored revision had 313 source/installed Python modules equal and a clean worktree throughout scoring (`attempt03/post_score_isolation.json`). The latest post-score repair has separate installed evidence.

A real-CLI native-file preflight rejects differing binaries. Runtime-health controls cover healthy history, actual node loss and empty sampling. Serial coordinator controls prove that a lost-node first unit prevents the second launch. G2 arithmetic controls cover 11 healthy/negative fixtures through the real CLI. These finite controls do not establish general reliability or continuous liveness between samples.

## Attempt03 — complete six-unit matrix, G2 FAIL

Historical **2.01 m inputs03**, Atlas off, CPU 10/11, domain 224. Order: seed0 B0/T1; seed1 T1/B0; seed2 B0/T1. Same policies, quotas, budgets and native files. All six units reached BRANCHES_CAP with slots=6 and branches=32.

| Seed | Preparation B0 / T1 (s) | Wall reduction | Non-native B0 / T1 (s) | Non-native reduction | Native count B0 / T1 | Valid certs B0 / T1 |
|---|---:|---:|---:|---:|---:|---:|
| 0 | 290.047 / 343.802 | -18.53% | 133.816 / 142.535 | -6.52% | 28 / 35 | 25 / 31 |
| 1 | 328.796 / 263.169 | 19.96% | 150.867 / 112.378 | 25.51% | 34 / 28 | 29 / 24 |
| 2 | 407.764 / 298.890 | 26.70% | 203.026 / 135.488 | 33.27% | 30 / 33 | 24 / 29 |

Non-native median reduction: **25.51% < 40%**; seeds0/1 also fail the per-seed 30% bar. Wall median reduction: **19.96%**, but seed0 is slower, so the 3/3 bar fails. Native consumed counts differ in every pair; seed1 certificate count regresses. These failures are not waived by improved certificates in other seeds or unchanged selected layout.

Passed observations: selected layout vectors and occupied corners match in all three pairs (maximum corner error 0 m); all six selected certificate IDs match captured raw request+response hashes with six valid native legs. Raw/stored SHA errors: 0. All six captures and sampled runtime-health checks pass, and all owned native processes stopped. Maximum simultaneous RSS: B0 1628.65 MiB, T1 1313.21 MiB (bound B0+32 MiB). Exclusive timeline closure errors: 0 s. Atlas activation is false in all units.

The final non-native formula includes geometric `connection_check` native service time, which the previous summary omitted. Original audits remain preserved. `attempt03/stage_costs.json` reports first certificate, native service costs, certification outside-RPC time, placement_frontier, compact_placements, scheduler_enforce_limit and key timings separately. Nested stage times must not be summed. T1's key counter reports owner image work under semantic_s; its decode_s=0 is not proof of zero actual decoding. Non-scored callback and archived-scene microprofiles retain that distinction.

Authoritative scored outputs: `attempt03/audit.json`, `g2_result.json` and `stage_costs.json`. `attempt03/result.json` PASS describes only sequence capture/runtime health, **not** G2 acceptance.

## Measured native variability and remaining blocker

The first eight captured local-phase requests match in all exact fields. The first connection/aperture IK requests have equal decoded solver inputs but differing byte-bound scene identities. Source inspection finds those identities validated rather than used for per-request IK reseeding. The native IK call has a 50 ms allowance; no change was made to it.

The same B0 installation also changes counts/certificates across archived repeats (`baseline_self_comparison.json`). Whole parameter-file hashes differ only in per-unit evidence/proposal-cache directory names; native parameters and binary hashes agree. This does not identify every cause of full-search variation.

A stronger non-scored control sends the same archived request in three fresh B0 processes, ten calls each. All 30 captured request field identities match. Each process returned nine successes and one failure; successful results include different unwrapped branches, with maximum joint difference **6.27667 rad**. Raw bytes, node logs, hashes and orderly exits are preserved in `native_ik_repeat01/`. This finite observation establishes native response variability for identical requests; it does not claim a population success rate or authorize changing any gate.

Two blockers remain separate: current measured client savings are insufficient, and native response variation prevents attributing differing search counts solely to client semantics. No additional scored retry is launched merely to seek a favorable native outcome. Any work changing the frozen native baseline or evaluation contract requires a new user ruling. Current thresholds and the T1-before-T2 dependency remain intact.

## Earlier attempts and rejected alternatives

- Attempt01 (`4ef8dc9c`): six units retained. Every T1 unit hit SESSION_RESOURCE_LIMIT with only seven valid certificates. Expanded field trees produced 6,623,982 accounting objects and 1,797,104,064 index bytes in the first failure. Shortened runs are not speedups. The existing build tree also installed different native machine code despite no native-source edits; mismatching files are preserved under native_build_mismatch. Compact images and explicit baseline-native pinning repaired these two causes.
- Attempt02 (`b3cfc48f`): seed0 B0 lost native processes before callback completion; signal sender unknown. T1 had already launched before the coordinator pause, contrary to the initial observation; interference_reconciliation01.json preserves the correction. T1 completed BRANCHES_CAP, but the pair is invalid and the remaining four units were not started. The original missing-RSS audit exception and corrected audit are retained; absent RSS is never filled with zero.
- Non-scored b3cfc48f callback profile: 493.55 s wall, 282.71 s callback-thread CPU; instrumented timing/workload is not scored savings. Archived-scene scalar fast-path probes are retained. A later custom ROS pickle-reducer prototype was slower (median pack .251 vs .140 s; unpack .196 vs .130 s for one archived three-scene request) and was not adopted.

## Isolation and retention

No Gazebo, Atlas resource overlay, primary-install write operation, production-default change, quota change or 2.117 m scene substitution was performed. Primary-install fingerprints nevertheless show three changes already recorded in the prior attempt: joint_command_capture core and two luggage_description calibration modules. Actor is unknown; no rollback was made and no claim of whole-install immutability is made. Attempt03 post-run fingerprints show the same three paths.

All failed runs, original diagnostics and negative controls remain under `docs/status/evidence/planning_track1_client_reuse/20261210/`. The root manifest indexes provenance and outcomes; per-unit manifests and boundary indexes retain raw/stored hashes. The role note remains open in the primary workspace. T1 is not accepted; T2 remains not started.

## Additional bounded WP-1.3 reuse — installed, not scored

A non-scored probe on the unchanged installed 0d25cfba candidate executed the original bounds function on every call. It observed 28,511 calls, 194 distinct input digests and 28,285 exact-key hits in a simulated 128-entry LRU. Original bounds computation took3.594s, complete-key construction .144s, and maximum LRU key storage155,648bytes. All captured raw/stored hashes verify, runtime samples are healthy, and owned nodes stopped (`frontier_repeat01/`). Instrumented request timing is not an accepted A/B comparison.

`frontier_inputs.py` now provides separate request-owned bounds/digest memos, with complete actual input bytes, at most128entries and1MiB of keys per operation. Only immutable outputs are retained; exceptions, cancellation/admission decisions and candidate work events are not cached. Explicit tracked dataclass/container roots enter existing SearchSession accounting. Metadata, nested geometry, every bounds parameter, signed zero, size limits, eviction, exception cleanup and request reset have behavioral controls. A finite session test proves growth can trigger the unchanged resource enforcement path.

Five alternating offline repeats of2048fixture calls (24distinct bounds inputs), including new-cache EventMemory measurement every32calls, preserve every digest and bound float bit. Median local time .228395s -> .019001s; new-cache accounted peak111,884bytes. This91.68% local reduction cannot be extrapolated to the required40% whole-request residual reduction.

Initial memory-control failure included synthetic test labels in the oracle total; the assertion was aligned to existing root accounting, and the original failure log remains. Related source controls115passed; complete installed suite264passed. Source/install parity314modules and in-memory compilation pass. Readiness06 passes with unchanged pinned native binaries and complete teardown. No new scored campaign or T2 work was launched. The earlier G2 failure and pending native-reproducibility ruling remain unchanged.
