# Acceptance repair maintainability -- 2026-11-18

User authorized implementation of the review in
`docs/status/evidence/repair_maintainability_review/20261118/REVIEW.md`.
Base: `c4b72876d83fd2dfb8b9170fb07913b9f2f5b36a`; existing unrelated dirty work is preserved.
Owner: eng/codex/gpt-6; one cohesive implementation, no delegation or live scoring.

## Scope

Unify persistent ownership guards for every destructive spawner path; extract
carry/release orchestration behind a narrow ROS-free interface; count selected
acquisitions by actual receipt identity; repair the runner teardown fixture;
add bounded receive/eviction/freeze diagnostics without nearest-frame fallback,
larger capture windows, waits or changes to native confirmation and deadlines.
GEN4 historical artifacts and verdicts are immutable.

## Acceptance

One offline execution per final test matrix, aggregation AND over these
deterministic behaviors (no population reliability or N-consecutive gate):

1. Adapter reconstruction with unresolved persistent ownership refuses both
   mask directions, clear and finalize before any destructive boundary call;
   released/unreserved healthy paths remain available. Exactly one injection
   remains enforced and ambiguous detach retains ownership.
2. Valid, incomplete, duplicate, wrong-identity, missing and corrupt captures
   retain fail-closed outcomes. Actual selection receipts define unique
   selected_count; one incomplete selection contributes one row and preserves
   all relevant reasons. GEN4 offline re-audit must remain INCOMPLETE and count
   three actual unique selections; write a new report outside attempt04.
3. Real runner main/finally fixture reaches injected audit failure, returns 1,
   writes the audit error and invokes owned teardown and ROS cleanup.
4. Capture diagnostics expose per-topic receive and eviction counts, monotonic
   order and frozen exact-stamp coverage with bounded size. Behavioral controls
   distinguish missing-at-freeze, memory/time eviction and a subsequent exact
   arrival; none substitutes adjacent stamps or changes capture completeness.
5. Existing affected callback/replacement/release, audit, readiness and observer
   tests pass with zero failures/errors/skips. Healthy and negative capture
   controls exercise real audit entry; CLI controls use production/run.sh.

Environment: source modules over pinned ROS/install interfaces through
`scripts/production/run.sh ... python3 scripts/production/test_source.py`.
Focused files: test_rigid_attachment.py, test_entity_replacement.py,
test_simulation_release.py, test_acquisition_capture.py,
test_operation_capture_wiring.py, test_joint_operation_observer.py,
scripts/production/test_suction_input_evidence.py and test_rehearsal.py;
new coordinator controls are added to the same invocation.
Exact argv, tested source hashes, revision/dirty state, stdout/stderr, JUnit and
failed tmp cases go to `docs/status/evidence/acceptance_repair_optimization/20261118/`.
Build/install affected-scope parity is required before calling the installed
artifact qualified; no Gazebo stack, fresh world or scored slot is authorized
by this offline task. Live behavior, capture overhead and GEN4 root cause remain
not_evaluated.

## Evidence budget and failure capture

T0: commands, revision/dirty, hashes, timing, results, inventory every check.
T1: coordinator boundary calls and capture counters in deterministic controls.
T2: preserve failing fixture inputs, output, JUnit and traces before a rerun;
all offline cases are finite, so the bounded window is the whole failing case.
T3: only if those boundaries do not explain a failed control.
Budget: 256 MiB total offline evidence, 16 MiB per synthetic case; no sensor bag.
Keep unresolved failures; after closure raw fixtures follow the agreed 14-day
retention, summaries/identity/results stay permanent. Missing control artifacts
mean incomplete evidence, not a pass. No timing benchmark is claimed.
