# Track 1 client reuse qualification

Status: T1 remains unaccepted. Attempt01 failed; attempt02 has no valid paired result. No T2 or execution authorization.

Plan revision: `eb5caf75940af97d1133139c5a11cfdab3b1af9a`, with user-authorized 2026-12-10 G1-T1 wire amendment appended to the plan. Exact scene_cdr bytes and complete deserialized field identity replace whole-request padding-byte equality. Actual certificate hashing remains sha256(raw_request + raw_response). Original wire01 failures and all 60 diagnostic captures are preserved.

## Implementation

Independent uint8 buffers in connection/IK/view transport; read-only ACM fixed-point check; request-local compact immutable scene images with complete-byte cache keys and exact semantic identities; independent thawed readers; phase-query immutable templates replace serialization/deserialization round trips. Session accounting retains all cache roots. Frontier binding uses complete private comparison bytes (never deserialized), preserving signed-zero distinctions and rebind checks without repeated repr/digest calculation.

WP-1.4 retains existing EventMemory behavior: the baseline already skips unchanged roots only when there are no polled mutable nodes or pending mutations. No unproved rescan shortcut, cap or eviction change was introduced. Generator event ordering remains unchanged.

Generation 2 retains one compact image per distinct raw scene for the request and charges it through existing session roots. Mutable scene callers recompute every actual field; only byte-equal inputs reuse semantic results. The 1024-entry object semantic cache may evict entries without changing scene identity.

## Validation so far

- Before edits: 312 isolated installed planning Python modules exactly matched source, with no product source diff from 2a072a35. Frozen copy: install-plan-opt-base. Pre-primary-install fingerprint saved.
- Installed controls: 245 passed, all planning module origins under install-plan-opt. Evidence: installed08.log, installed05.xml and origins05.json (latest installed run).
- Fixed witnesses: 15 archived cases (failures and successful selected witnesses), B0 and T1 native validators, zero verdict differences against each other and recorded archive; both processes stopped. fixed_witness01/result.json.
- readiness01 refused a parent-process thread CPU affinity mismatch in about 3 seconds, before scoring; all three children exited 0. readiness02 uses taskset from process creation, passes in about 3 seconds, all children exited. Both attempts retained.
- Frozen decode probe on one real archived scene: hit reconstruction about 27–35 ms versus direct decode 92–126 ms; first freeze about 229 ms. These are microbenchmarks, not complete-preparation speedup.
- Replacing arbitrary obstacle serialization by Python tree reconstruction was measured slower (about 75–86 ms vs 13–15 ms for 750 objects); that substitution was not adopted.

## Pending

G2-T1 alternating seed0 B0/T1, seed1 T1/B0, seed2 B0/T1; complete performance/layout/RSS/closure audit and final primary install fingerprint. T2 remains gated on complete T1 acceptance.

Evidence root: docs/status/evidence/planning_track1_client_reuse/20261210/.

## Attempt 01 failed; generation 2 repair (2026-12-11)

All six units were captured. T1 stopped at SESSION_RESOURCE_LIMIT in all three seeds (7 valid certificates each), while B0 reached BRANCHES_CAP. T1 paired total RSS peaks were 3263.67/3085.42/3038.03 MiB versus B0 1301.68/1562.06/1269.79 MiB. These shortened T1 runs are not speedups. attempt01_verdict.json records failure; raw/stored SHA errors are zero. The first T1 failure recorded 6,623,982 accounting objects and 1,797,104,064 index bytes, concentrated in retained state.

Native file hashes also differed: the existing build directory installed different executable code from the frozen baseline despite no C++ source edits. The first campaign is therefore not a qualified single-factor performance comparison. The mismatching files are retained under native_build_mismatch; native_pin02.json records pinning T1 to the archived A0/B0 three-node bytes after the build. A new real-CLI preflight rejects any differing native binary before scoring; healthy and mismatch-negative controls passed through scripts/validation/gate_controls.py.

Generation 2 replaces expanded retained field trees with compact immutable in-process images, retains complete byte keys and field semantics, and keeps every image visible to the existing session accounting. Each unique raw scene is decoded once for the request. This private codec does not accept wire/archive pickle inputs; external data still uses ROS CDR. Mutable readers always receive independently reconstructed messages. Arbitrary mutable scene identity is recomputed from all actual fields when using the request owner.

A new 750-obstacle/16-template regression refuses the old installed implementation at 531,086,988 accounted bytes and passes the compact implementation under its 32 MiB finite-fixture bound. Installed controls: 247 passed (installed09.log/xml and origins09.json). readiness03 passed in 3.31 s with the common pinned native binaries and all children stopped. Fixed native witness results are reused for the unchanged B0 binaries (15 cases already compared against recorded archive, zero differences); client field/aliasing and memory behavior are retested.

The same G2-T1 six-unit matrix will run in attempt02 at a new clean commit. Thresholds, budget, quotas, source scene and policy are unchanged. First-campaign evidence remains intact.

## Attempt02 invalid pair; runtime guard and generation 3

B0 seed0 lost all three native nodes while preparation was still active. The signal sender is unknown. Its recorded callback took 623.70 s and stopped at IMPROVEMENT_WINDOW_EXHAUSTED. Missing RSS observations cannot be filled with zero or treated as a healthy runtime. The original audit exception and corrected read-only audit are both preserved.

The coordinator had already started T1 seed0 before its pause; interference_reconciliation01.json corrects the earlier claim that no next unit started. T1 was allowed to complete, reached BRANCHES_CAP (6 slots / 32 native / 32 branches), and captured 28 valid certificates. Its callback was 382.87 s, native service total 232.63 s, non-native residual 150.25 s, and simultaneous total RSS peak 1350.09 MiB. This is an unpaired diagnostic, not an accepted speedup. The remaining four units were not started. All boundary and payload hashes were verified without error.

The new planning_runtime_health.py gate rejects the actual native-loss archive and empty sampling; its healthy historical control passes. planning_replay_sequence.py checks durable capture and runtime health after each unit and before the next launch. Real CLI healthy/negative synthetic producers verified that a lost-node first unit prevents any second launch. These finite controls establish the observed launch boundary, not continuous process liveness or product reliability.

Generation 3 first profiles the unchanged b3cfc48f installed client without scoring. Source-only frontier changes eliminate per-cell temporary arrays while retaining NumPy arithmetic order and every work event. Independent eager-reference controls compare exact slot IDs, packed float bits, candidate order and work counts across one-event and large batches. No install edits occur while the profile runs. The next scored sequence requires a new clean revision, installed controls, native identity preflight and unchanged acceptance thresholds. T2 remains gated.

Generation 3 implemented and installed: scalar field fast path plus serialize-and-freeze ownership for internally built phase scenes. The latter cannot accept a caller-supplied raw/message pairing; later mutable builder changes cannot alter the frozen image. Installed suite: 250 passed, 0 failures (installed10.log/xml; origins10.json). Source/install parity: 313 modules, 0 differences. readiness04 passed in 2.49 s; all children stopped. Native nodes are pinned again to B0 and recorded in native_pin03.json.

Non-scored b3cfc48f profile completed in 493.55 s with 282.71 s callback-thread CPU. It identifies recursive field-tree construction/reconstruction and cold scene decoding as remaining costs; instrumentation changes workload/timing, so no scored savings are extrapolated. Real archived-scene microprofiles (scene_profile03/04) show the scalar fast path reducing profiled freeze from .127 to .099 s and mutable semantic construction from .120 to .083 s on that finite scene. The full target remains unproven until paired scoring.
