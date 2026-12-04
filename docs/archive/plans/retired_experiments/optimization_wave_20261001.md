# Optimization & Debt Retirement Wave (OPT-20261001)

- owner: TBD (dispatch per phase when scheduled)
- status: planned, not dispatched
- created: 2026-10-01
- depends_on: FRAME-MIGRATION-20260929 INTEGRATION (Q-20260929-12) for every
  code phase; P0/P7 are documentation/tooling only and may start earlier
- source inventory: OPEN.md audit 2026-10-01, ST09 g4/g5 rehearsal findings,
  real_scenario.md severity list, campaign memory (atlas integration, capacity
  analysis, sim/eval ops, mailbox ops)

## Purpose

Retire the debt the accepted waves deliberately deferred, harden the driver
layer the ST09 rehearsal exposed as fragile, and take the functional/
performance optimizations that were out of scope for contract migration.
Nothing here changes frame-contract semantics; every code phase re-opens the
proof chain it touches and refreshes proofs by the standard checker rules.

## Hard timing gate

All code phases (P1-P6) start ONLY after FRAME INTEGRATION has closed against
the frozen ST09 candidate. Before that, editing any module listed in a frame
interface row's sources invalidates runtime proofs against a frozen release
and is forbidden. P0 (mailbox/docs reconciliation) and P7 (mailbox tooling,
outside the proof source set) carry no such risk and may run earlier.

## P0 — Mailbox & row reconciliation (docs only, anytime)

Scope:
- OPEN.md audit sweep:
  - Q-20260915-4 / Q-20260915-7 (DYNAMIC-SUCTION ST-1 + INTEGRATION, threads
    still `open` since 2026-09-15): verify actual completion against later
    waves; close with evidence pointers or re-scope explicitly.
  - Q-20260930-2 (ST09 g4): superseded + acknowledged 2026-10-01 14:34;
    remove per stop_required.
  - Q-20260921-1 (PAYLOAD-GEOM): behavior folded into later chains; verify
    and close or narrow to real residue.
  - Q-20260916-3: surface PRE 4-6 / HYG 17-19 choice to the user; record
    decision.
- RS reconciliation matrix (REAL-SCENARIO-20260920): for RS-27, RS-2, RS-3
  (plus status notes for RS-6/RS-7): map each row's acceptance gate to the
  frame ST09/INTEGRATION evidence that now exists; disposition each row as
  closed-with-reference / rewritten-to-v1-residue / still-open. v2 semantics
  already rewrote RS-2 (measured-only AddPlacedBoxV2 ledger) and partially
  RS-3 (expected_map_revision + geometry_hash binding); the v1 driver paths
  are unchanged and remain the residue.
- Post one reconciliation Reply on the REAL-SCENARIO thread with the matrix.

Acceptance: OPEN.md contains no row whose request text misrepresents real
remaining work; every disposition cites evidence paths. No source file touched.

Effort: S (half a session).

## P1 — Retire the packing atlas-identity exemption (first code item)

Scope: `test_placement_geometry_identity_live` fails on base and candidate
identically with `ATLAS_IDENTITY_UNVERIFIED: urdf hash missing`; the exemption
is accepted, not fixed. Mirror the launch-side identity assembly (UrdfIdentity
/ measured urdf sha256) into the packing test harness path so the atlas strict
check has both hashes. Do NOT weaken `atlas_runtime.verify` (strict stays
fail-closed).

Acceptance: packing suite passes with the exemption note removed from the
acceptance docs; failure identical on base/candidate no longer required
because neither fails. Matched regression recorded.

Effort: S-M.

## P2 — Driver host-object debt (the `_planner` class of bug)

Scope:
- Attribute inventory for the four-layer eval driver inheritance
  (PickRetreat -> PlaceSmoke -> CargoMapIntegrate -> MotionOcc): declare every
  host attribute in `__init__` (None defaults where mode-dependent); retire
  test-injection-only names. No production path may reference an attribute no
  production path assigns (the `_planner` bug: `self._planner` never assigned
  in production, only injected by tests; two call sites crashed on it, one
  dormant since 0dec673, one from ST09 g4 624229c).
- Promote `motion_executor._wrap_near` to a public helper (or shared module);
  delete the redundant local import at motion_planner_node.py:604 (the name
  is already top-level-imported at line 62).
- Failure-path evidence parity: every fail_code path dumps its inputs
  (probe failure must dump the probed waypoints; attempt-15 lost exactly this
  and stalled diagnosis for ~2 h).
- Mode-matrix test: frame/legacy x probe on/off x fault on/off constructs the
  driver and runs the chain against stubs end to end; no AttributeError is
  reachable in any mode.

Acceptance: mode-matrix green; grep assertion (test) that no driver file
references `self._<name>` absent from a declared-attribute list; failure dumps
reviewed against the EVENT_ORDER evidence format.

Effort: M.

## P3 — Import-layering cleanup (230 function-level imports)

Scope:
- Classify every function-level `luggage*` import into: cycle / heavy-lazy /
  ROS-free / test-injection / redundant.
- Add enforced layering contracts (import-linter or an equivalent test):
  `luggage_description` must stay rclpy-free; declared DAG
  description -> planning/packing/perception -> gazebo.
- Fix cycles by extraction/down-migration (dependency inversion where cheap,
  e.g. the adapter move to luggage_planning already did this); heavy-lazy
  becomes init-time import stored on the instance; test-injection becomes
  constructor injection; redundant ones deleted outright.
- Whitelist the residual legitimate set (optional backends only) in the
  contract config.

Acceptance: contracts enforced in the test suite; function-level import count
below the whitelist; import graph tooling runs green offline.

Effort: M-L (mechanical but wide; high regression value per the ST07 lesson
that single-path tests miss cross-scenario defects).

## P4 — Probe & runtime budget hardening (reconcile with ST09 g5 first)

Scope (only the parts g5 has NOT already landed by ST09 closure):
- Probe timeout as an explicit driver parameter sourced from the selector
  yaml (same source as the server gate), not a bare literal.
- Prewarm: after graph READY, fire one trivial ProbeMotionSegmentV2 so the
  first real placement never pays MoveIt planner initialization.
- Record probe inputs and per-probe latencies in dumps.

Acceptance: rehearsal runs show no BOUNDARY_TIMEOUT class; first-call latency
spike measured and documented (before/after prewarm).

Effort: S, after reconciliation diff against the g5 tree.

## P5 — Functional optimization (each gated by an ADR + measured baseline)

- Transit corridor (atlas runtime residue): diagnose and widen the transit
  segment corridor that blocked live integration beyond the first placed box.
- Aperture capacity binding: capacity is bound by aperture, not volume
  (capacity/orientation analysis). Parameter study over aperture geometry vs
  achievable orientation set; propose structural/parametric change; define a
  capacity re-measurement protocol; only then implement.
- GT reference mismatch: YOLO accepts textured meshes only; plain-box
  generation is gone; GT reference pairing is undecided. Decide the GT oracle
  policy (affects every GT-based metric), then implement the rematch.

Acceptance per item: ADR with measured before/after using the existing
capacity/orientation tooling; no placement-accuracy regression on the matched
regression battery.

Effort: M per item; sequenced, not parallel.

## P6 — Performance & ops

- BLAS fan-out root fix (thread pinning / numpy config) replacing the ufunc
  workaround.
- FastRTPS ~24 MB/s large-frame pressure: QoS/fragmentation audit; document
  network-path findings for the D555 large-frame DDS drops (established:
  network, not stack).
- Controller race-restart pattern: harden stop_sim/restart sequencing.
- Offline toolchain: make fcl/rtree available offline (or stub contracts);
  productize the mcap bag reader (bag_mcap_source.py) into a supported tool.

Acceptance: each item lands with a measurement note; no behavior change on
the eval batteries beyond the documented effect.

Effort: S-M per item.

## P7 — Mailbox tooling (not proof-bound; verify tooling location first)

- Fix the Q-id allocator to always take max+1 from the live OPEN.md at write
  time (history-id reuse bug).
- Make reply posting immune to the question-notify corruption of runnable
  thread metadata (separate thread / explicit locking; productize the current
  manual workaround).

Acceptance: a concurrency test posts N questions/replies with zero id reuse
and zero frontmatter corruption.

Effort: S.

## Explicitly out of scope

- Any frame-contract semantics change (message fields, checker rules, proof
  format) — those belong to the frame campaign lineage only.
- Hardware campaigns, scored runs of any kind.
- Capacity structural redesign beyond the P5 parameter study + ADR.
- Anything touching the frozen ST09 candidate before INTEGRATION closes.

## Verification & sequencing rules

- Per phase: focused tests + matched base/candidate regression battery
  (description / planning / gazebo / packing) with collected node IDs.
- Any phase that touches a frame interface row source must refresh that row's
  runtime proof into a NEW evidence dir and update the row — standard checker
  rules; budget one proof-refresh pass per phase.
- Phases are ordered P0 -> P1 -> P2 -> P3 for the debt arc; P4 waits on g5
  reconciliation; P5/P6 items are independently dispatchable after the gate.
- Every phase ends with a thread Reply on its dispatch thread; OPEN.md rows
  are added per phase at dispatch time (this document is the master plan).

## Risks

- Hash invalidation timing: the single largest risk; enforced by the hard
  timing gate and per-phase proof-refresh budget.
- Scope creep in P5: each item gated by ADR-before-implementation.
- Overlap with g5's live tree (P4): reconcile diff before executing.
- Wide mechanical edits in P3: high touch count; run the full battery and
  the behavioral-mutation gates, not just imports.
