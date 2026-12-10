# Track 1 client reuse qualification

Status: candidate implemented; performance gate not evaluated yet. No T2 or execution authorization.

Plan revision: `eb5caf75940af97d1133139c5a11cfdab3b1af9a`, with user-authorized 2026-12-10 G1-T1 wire amendment appended to the plan. Exact scene_cdr bytes and complete deserialized field identity replace whole-request padding-byte equality. Actual certificate hashing remains sha256(raw_request + raw_response). Original wire01 failures and all 60 diagnostic captures are preserved.

## Implementation

Independent uint8 buffers in connection/IK/view transport; read-only ACM fixed-point check; request-local immutable scene trees with complete-byte cache keys, shared immutable obstacle subtrees and exact semantic identities; independent thawed readers; phase-query immutable templates replace serialization/deserialization round trips. Session accounting retains all cache roots. Frontier binding uses complete private comparison bytes (never deserialized), preserving signed-zero distinctions and rebind checks without repeated repr/digest calculation.

WP-1.4 retains existing EventMemory behavior: the baseline already skips unchanged roots only when there are no polled mutable nodes or pending mutations. No unproved rescan shortcut, cap or eviction change was introduced. Generator event ordering remains unchanged.

The bounded scene cache can evict entries and decode them again; this is not an unbounded once-per-request scene retention claim. Arbitrary mutable scene callers continue using SceneIdentity's byte-checked implementation; only request-owned immutable scene paths use subtree semantic reuse.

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
