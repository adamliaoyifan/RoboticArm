# S2 legal whole-branch proposals and known-branch search allocation

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-LOCAL-BRANCH-SEARCH
- owner: eng/codex/gpt-6
- base_revision: b3856c0d1dca64767fbb898e3fbe4c66bbc46de7
- plan_revision: b3856c0d1dca64767fbb898e3fbe4c66bbc46de7
- depends_on: S2-CONNECTION-CAPTURE

## Measured trigger and scope

O regression06 third stack: first8 local candidates lack place branches; ninth
has2 pick/2 place branches but carry takes265.856s. The first carrying branch
consumes most preparation time before another place branch is tried. Finite
scene-preserving diagnostics found one checked connection to an alternative
whole-branch winding; all single-J5 trials failed. Mixed stochastic results are
not a speedup or reliability claim. Implement generic planning proposals and
known-alternative time allocation, not a case-specific successful endpoint.

## Design and invariants

1. New focused ROS-free policy uses the actual loaded model's canonical six
   bounded revolute joints. For each native place branch/pick-lift reference,
   choose constant integer2pi offsets per joint that keep EVERY incoming and
   outgoing point within URDF bounds, minimizing raw entry travel. Never wrap
   points independently or clip to bounds. Whole-branch contact join is exact.
2. Proposals have distinct IDs and retain native source branch and integer-turn
   provenance. One preferred proposal per original place family comes before
   raw fallbacks. Original native evidence remains immutable; original variants
   remain in the bounded proposal list. Pick branches/actual initial joints,
   spatial targets, grasp, box geometry, O, padding and ACM do not change.
3. Policy is explicitly constructed with the actual EndpointModel in production
   prepare owner. Generic isolated planners may omit it for tests with no model;
   production cannot silently infer joint bounds from fake fixtures or globals.
4. Carry child deadline divides actual remaining planning time among the known
   remaining admissible branch attempts, capped by existing global/per-candidate
   limits. Certification reserve/global deadline remain. A child exhaustion
   cannot erase the next known branch's share or become physical unreachable.
   This is fairness among known alternatives, not a complete anytime scheduler
   over unenumerated future placements; disclose that limitation.
5. Every proposed plan still goes through exact connections, controller timing,
   whole native certification, endpoint/scene/attachment binding and execution
   barriers. No runtime modulo, automatic loaded replanning, cache promotion,
   observation trigger or new physical tolerance. No CLI/plugin dependency.

Owned scope: new joint_operation/local_branch_search.py, planner.py, prepare_node.py,
focused pure/native tests, closest README and production install byte checks.
No foreign paths, map/perception changes or geometry tuning.

## Decision-complete focused acceptance

All deterministic cases run once, AND across cases; this is finite conformance,
not per-box population reliability. Each listed mechanism must be triggered
>=1time, absent cases not_evaluated. Freeze source+dirty bytes before each run;
preserve failures and do not edit sources during tests/build/native execution.

Pure policy/assembly matrix:

- Each of6 joints: a legal full-turn alternative is produced when useful;
  all path points remain bounded and raw evidence unchanged. Only one constant
  shift per joint, shared incoming/outgoing contact exactly equal.
- Endpoint-only shift that would violate an interior/outgoing bound is refused;
  raw branch retained. No legal beneficial shift is identity-preserving (no new
  fake branch). Full-turn alternatives never change XYZ/grasp/attachment.
-2 original place families: first2 policy proposals cover both; raw fallbacks
  retained and all IDs/turn traces deterministic. Duplicate preferred=raw is
  not repeated; malformed model/canonical joint mismatch rejected explicitly.
- Recorded real-model fixture:99 incoming/outgoing rows from archived local
  response; actual production policy contains the same alternative endpoint
  previously independently checked by native connector. Every row/all23 link
  FK agrees <=1e-9 numerical matrix error and every row within URDF limits.
  This uses archived sensor-driven geometry only; no truth/catalog online.
- Controlled clock: first carrying branch uses its assigned child slice and
  fails, next branch still runs and certifies before original deadline. Single
  known branch retains all planning time. Global deadline/cancel/cap and invalid
  certificate still refuse, and original pick-alignment failure skips that pick.

Native matrix, one constructed case each:

- Existing endpoint+complete-plan and opening tests remain passing.
- New native six-leg test with actual legal +/-pi overlapping wrist range:
  raw native place branch and generated equivalent proposal are distinct;
  selected complete plan has consistent winding and passes native full-chain
  controller-sampled certificate. Save source native receipt, proposal trace,
  final plan and all native boundaries. Isolated model, not S20 qualification.

Exact focused command (source Python, installed generated/native interfaces):

```
scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py -q src/luggage_planning/test/test_local_branch_search.py src/luggage_planning/test/test_joint_operation_planner.py src/luggage_planning/test/test_joint_operation_connection.py src/luggage_planning/test/test_connection_completion.py
```

Use the existing frozen gate runner for domain175 native endpoint/aperture suites,
then domain175 preparation owner suite to prove production wiring; nodes must
exit0/executor joined, all raw/stored capture hashes valid. Build production and
require all check_install checks, including new policy module's exact source
bytes. Commands and environment archived per attempt. No performance/SLA bar.

The full-model3-box rerun is a separate integration generation after committing
and freezing these product bytes. Do not alter/rejudge regression06 into a pass.

## Evidence contract

Root existing loading_tolerance_go/20261113, per-attempt fresh folders,512MiB
cap per scoped/native gate. Source/test layer32MiB; policy/clock fixture inputs,
outputs and traces4MiB/case; archived real-model case references and transforms
32MiB; native scenes/requests/responses256MiB; install/build32MiB. Capture T0
revision/config/commands/time and T1 per-stage outcomes; failure includes actual
input/model/branch/clock/native response at that boundary. No sensor stream for
pure/native cases, no simulator/controller. Preserve all failures. Any missing
required sample/hash/teardown/drift check makes acceptance incomplete.
