# 2026-12-03 -- Planning loop root-cause review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read PLANNING_LOOP_TIMING_ROOTCAUSE_20261203.md and targeted historical source,
archived MoveIt source and RC6 counterfactual JSON. This is a discussion review,
not a reproduction of the campaign, implementation, or live safety test.
Accept correction of prior server-build/map-RPC/retry cost attribution.

## Verification

Historical b7c36f73 RequestInputKeys memoizes snapshot object identity, decodes
the full scene and recursively hashes its fields on a miss. The complete key
also consumes scene/map revision, geometry/model identity, transform and surface
bytes, with a distinct OccupancyGuide contract. A scene-byte cache must not
replace this complete witness identity.

receipt_window requires positive map_revision while observer.cpp increments it
only on changed cells. The malformed latch precedes interval receipt lookup.
RC6 counterfactual shows 189/189 window keys and no identity/pre-settle/revision
check failures after excluding zero-revision startup receipts; it does not by
itself prove a spatial bound reduction or a completed next-box cycle.

Archived MoveIt 2.5.9 ExecuteTrajectory callback accepts cancellation without
calling stopExecution; a separate preempt method exists but is not wired there.
Current worktree motion port sends cancel_goal_async to its action handle and
correctly retains ownership on acknowledgement. No cancellation was exercised
by the historical run; physical stop latency remains unmeasured.

## Judgment

- RC1 44.65 s is uninstrumented post-scene work, 54.3% of 82.20 s. The 52.10 s
  slow gaps include scene work; 28 times median1.58 is not 52.10. Keep driver
  preparation84.47 distinct from service82.20.
- Same map_revision does not establish same source epoch, scene/model/ACM,
  cargo/attachment, observed freshness or measured starting state. Cache heavy
  immutable content while checking lightweight complete identities atomically.
- Start with request-scoped byte-to-semantic memoization, preserving padding
  normalization on new byte strings and complete keys. Cross-request validity
  reuse is not required for this optimization.
- RC2 savings overlap and cannot be added blindly. Reported CPU utilization
  rejects saturation; it does not identify a particular waiting mechanism.
- Preserve suffix certification initially while removing duplicate same-input
  work. Reducing certification to next leg changes scope and is a separate gate.
- Prefetch reads immutable snapshots and can validate predicted terminal-state
  geometry, but submission still checks actual state and post-barrier attachment,
  scene and source freshness. A predicted certificate is not current authority.
- JTC replacement support does not mean autonomous OCC-aware replanning.
  Fast median IK/connection calls do not establish a real-time replanning loop.
- Stop transport must target the owned operation, observe controller termination
  and measured standstill and retain ownership under timeout/uncertainty. Avoid
  unscoped cancel-all; choose one coordinated stop path rather than racing two.
- Accept valid zero map revisions. Malformed receipt isolation needs explicit
  treatment when identity cannot be recovered; never silently drop a bad receipt
  inside the proof interval or renew stale free evidence.

Suggested priority: validate/fix cancellation and receipt correctness plus commit
the verified driver wiring; remove client hashing and duplicate protocol work;
introduce guarded prefetch; then evaluate trajectory optimizers against the new
baseline. No claimed 82-to38 or110-to45 measured improvement.

## Pointers

- docs/status/PLANNING_LOOP_TIMING_ROOTCAUSE_20261203.md
- docs/status/evidence/post_place_fusion_audit/20261203/single01/claude_review_20261203/RC6/rc6_counterfactual.json
- docs/status/evidence/post_place_fusion_audit/20261203/single01/claude_review_20261203/RC4/upstream_moveit_2.5.9/execute_trajectory_action_capability.cpp
- build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_planning/luggage_planning/joint_operation/search_keys.py
- build/agent-worktrees/canonical-phase-geometry-20261202/src/luggage_mapping/luggage_mapping/receipt_window.py
- build/agent-worktrees/canonical-phase-geometry-20261202/src/uld_occ_observer/src/observer.cpp
- build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/luggage_planning/joint_operation/motion.py
