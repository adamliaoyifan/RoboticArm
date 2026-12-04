# Bounded Cartesian corridor experiment

Status: proposed implementation and offline experiment plan, not dispatched.
Reference: agent/eng/master-pack-baseline-g3 at
b073f6b5569ef78f626f971bca2587541ce78a94. Do not import the rejected G3 -2
retry optimization into the comparison baseline: use its parent behavior or
disable that change identically in both arms, recording the exact revision.

## Decision and objective

Introduce an independent BoundedCartesianPlanner with injected transport and
validation dependencies. Keep existing Cartesian behavior as the default.
Experimentally substitute only the path-generation strategy for carrying
TRAVERSE and INSERT edges with constant reference orientation. First try the
unchanged straight reference, then a small deterministic family of detours
inside a bounded corridor. Do not replace MoveIt, the route graph, target
selection, final certification, or execution. Do not apply this class to the
lattice-generated segments, joint PORTAL_TRANSIT/RETURN, DESCEND or RETREAT.

Question: can limited positional freedom recover complete certified edges
that fail along the nominal Cartesian path, within an explicit wall budget,
without invalidating already successful references? Faster online n=2 and
deployment acceptance are outside this first experiment.

This plan authorizes no simulation by its existence. Implementation and isolated
MoveIt experiments require normal lineage dispatch. No Gazebo or Isaac motion,
no further campaign_01 witness, and no hardware runs are part of this scope.

## Architecture and proposed files

- luggage_planning/cartesian_corridor.py: ROS-free dataclasses, geometric frame,
  reference projection, deterministic waypoint generation and metrics.
- luggage_planning/bounded_cartesian_planner.py: bounded search orchestration
  with injected backend and checker; no ownership of ROS node or live scene.
- moveit_edge_adapter.py: small strategy selection/injection and existing GraphEdge
  conversion. Extract existing Cartesian call/normalization/retime steps only as
  needed to reuse them without recursion or duplicating thresholds.
- route_producer_factory.py: inject the chosen strategy and resolved policy.
- Focused unit/adapter tests and scripts/g3/corridor_edge_experiment.py for the
  versioned offline comparison. These interfaces/scripts are proposed, not present.

Keep the public callable edge_builder(from_node, to_node, edge_class,
candidate=None, scene=None) and its successful GraphEdge result unchanged.
Existing failure handlers receive named RoutePlanningError detail; they must
not silently multiply the corridor's own retries. Cache identity includes
strategy/version, policy digest, reference path, exact endpoints, model, load,
attachment and scene dependencies. Baseline and corridor results cannot alias.

## Planner interface

```python
class BoundedCartesianPlanner:
    def __init__(self, cartesian_backend, retimer, trajectory_checker, clock): ...
    def plan(self, request: CorridorEdgeRequest) -> CorridorEdgeResult: ...
```

All dataclasses are immutable or own deep copies. Pose quaternions use xyzw;
lengths are meters, joint/angular values radians, times seconds or explicitly
named monotonic nanoseconds. Joint arrays use the declared six-joint order.

### Inputs: CorridorEdgeRequest

| Field | Definition |
|---|---|
| request_id, candidate_id, edge_id | Correlation IDs, never a cross-request geometric key |
| edge_class, load_state | G1 permits carrying TRAVERSE/INSERT only |
| joint_names, start_q, goal_q | Exact graph endpoints and joint order; goal branch is fixed |
| reference_poses_world | Original synthesized waypoint reference, preserving TCP frame and orientation |
| tcp_link, model_digest | Actual TCP used by the edge builder and model identity |
| scene | Request-frozen world/occupancy/ACM plus effective scene digest |
| attachment | Measured payload dimensions and rigid T_tcp_box; included in identity |
| container_transform | Full world<-container transform for deterministic detour axes |
| constraints | Resolved policy below, including existing thresholds and version |
| deadline_mono_ns | Absolute parent budget deadline; never refreshed on a detour |
| cancellation | Callback/token checked before and after each external operation |

Validate the reference's FK start/goal agreement before search. Missing frame,
joint order, policy value, attachment or scene identity is an input failure.
Do not obtain GT or consult a changing map while generating detours. Monitor
scene identity before each backend operation; change aborts the experiment case.

### Outputs: CorridorEdgeResult

| Field | Definition |
|---|---|
| status | VALIDATED_EDGE, NO_VALIDATED_PATH, BUDGET_EXHAUSTED, INVALID_INPUT, SCENE_CHANGED, CANCELLED, BACKEND_ERROR |
| trajectory | Retimed six-joint trajectory with velocities/accelerations where required; present only on success |
| proposed_waypoints_world | The selected reference or detour, not a claim about actual FK path |
| variant_id, planner_version | straight or deterministic radius/direction ID |
| scene_digest, policy_digest | What was actually validated |
| terminal_errors | FK position/orientation and actual final joint error against the graph destination |
| path_metrics | FK max lateral deviation, progress/backtracking, length ratio, orientation error, clearance, joint/singularity margins |
| validation | Checker ID, sample policy, raw checks and refusal reason/contact pair |
| attempts | Every proposed variant: raw backend code, fraction, validation outcome and phase timings |
| budget | Start/deadline/end monotonic stamps, overshoot and call counts |
```
VALIDATED_EDGE is not a complete route certification or execution authorization.
No partial trajectory is returned as a success. NO_VALIDATED_PATH means this
finite candidate bank failed, not that the target is physically unreachable.
```

Backend methods accept an absolute deadline and return raw MoveIt results without
collapsing codes into sampler miss. Each asynchronous call uses a generation token;
a late result cannot mutate the graph or become a winner. If the service cannot
cancel, stop launching work after timeout and quiesce it before another trial.
Record RPC wait and server-reported work separately.

## Constraint quantities and experimental values

First generation handles a nonzero straight segment with constant reference
orientation. References with bends, orientation changes or unsupported phases
delegate to the unchanged Cartesian strategy and are counted as not eligible.
No flattened replacement of a multi-segment reference is permitted.

For endpoints p0 and p1, define L=||p1-p0||, e=(p1-p0)/L,
s(p)=dot(p-p0,e), and d_perp(p)=||(p-p0)-s(p)e||.
The corridor is a capped cylinder: 0<=s<=L with numerical longitudinal tolerance
1 mm, d_perp<=r. Numerical tolerances are not obstacle inflation reductions.
Checking sample deviation is necessary but not a proof of continuous clearance;
use the certifier's interpolation plus adaptive refinement/motion validation
and report its actual resolution. Any unresolved validation interval is refused.

| Quantity | G1 contract |
|---|---|
| Candidate lateral radii | 0.01, 0.02, 0.04 m, fixed research sweep; these are geometric freedom, not safety margins |
| Radius admissibility | Skip radius r>L/4; no radius expansion beyond 0.04 m |
| Orientation | Same constant reference; max angular error <=min(existing endpoint/path limit, 0.02 rad); no new tilt freedom |
| Endpoint position | <=min(existing endpoint limit, 0.002 m) |
| Endpoint joint compatibility | Each joint <=min(existing handoff tolerance, 0.01 rad) from the fixed goal_q; do not relabel another IK branch as the same graph node |
| Start joint compatibility | Must match the declared start within the existing start contract; no hidden bridge motion |
| Progress | Nondecreasing s along the final trajectory within 1 mm numerical tolerance; bounded longitudinal interval |
| Geometric length | Actual FK TCP length <=1.25 L; reject zero-length/ill-defined references from detour mode |
| Collision clearance | Inherit and freeze existing policy; all robot/tool/payload/occupancy checks remain; no new ACM exemptions |
| Joint/branch/wrist/singularity | Inherit and export exact current thresholds; missing values block the experiment, never assumed safe |
| Joint excursion | Keep existing reference-distance denominator L for acceptance so a longer detour cannot dilute rad/m; also report actual-path normalization separately |
| Dynamics | Existing retime, position/velocity/acceleration limits; validate the retimed interpolated path, not merely its knots |
| Fraction | Existing minimum retained as preliminary filter; additionally require complete endpoint attainment. A 0.95 partial path is not sufficient |
| Per-call timeout | Existing configured Cartesian timeout, clipped to remaining deadline |
| Isolated edge trial | 10 s total wall including scene synchronization, all variants, retime and edge validation; same cap for both arms |
| Production integration | If later authorized, min(10 s, remaining parent allowance after certification reserve); parent stays 60 s, final cert 2 s |

Measured clearance must state collision geometry and units. The experimental
deviation numbers do not authorize real-world tracking errors or contact.
If a contracted clearance metric is unavailable, do not fabricate zero or pass.
When existing policy is penetration-only, report that limitation explicitly.

## Deterministic candidate generation and selection

1. Submit unchanged straight reference first. If it passes all checks, return
   immediately; do not spend budget optimizing a valid baseline edge.
2. Only geometric/kinematic refusals permit detours. Scene mismatch, cancellation,
   invalid input and unavailable backend abort. A timed-out service is drained
   before considering another call under the same remaining budget.
3. Build orthogonal axes u,v perpendicular to e using projected container axes,
   with a declared deterministic fallback when projection is degenerate. This
   avoids world-axis assumptions and keeps repeated transformed inputs equivalent.
4. For each eligible radius ascending, try +u,-u,+v,-v in that fixed order.
   Interior waypoints are p0+L*e/3+r*d and p0+2*L*e/3+r*d, followed by p1.
   All orientations stay equal to the reference. The original start is supplied
   as the backend start state. At most 13 backend calls including straight;
   the total deadline usually stops earlier. No diagonals or random waypoint
   search in this generation.
5. Use the existing Cartesian backend on this polyline, retime, and check actual
   FK and all constraints. Return the first fully validated variant. A polyline
   need not have smooth Cartesian tangents; retimed joint behavior and limits
   must pass. Do not add an unchecked smoothing pass afterward.

Thus the new class does not yet solve a general tube-constrained optimization.
Its guarantee is a finite tested detour family. A failure cannot rule out curves
outside that family. Candidate ranking beyond radius/order is deferred; record
deviation, clearance and length to inform a later cost function if warranted.

## Configuration and integration boundaries

Proposed parameter: cartesian_strategy=legacy|bounded_corridor, default legacy.
It is independent of corridor_planner=graph|lattice. Select request schema does
not change. Factory injection sets the strategy on the edge adapter. The chosen
mode, eligible phases and effective policy are exported in runtime parameters.
If lattice is selected, report bounded strategy not applicable to lattice edges;
do not claim the experiment changed their behavior.

Emit raw provenance planner_backend=get_cartesian_path and
path_strategy=bounded_corridor_v1 separately. GraphEdge attributes include actual
waypoints and validation identity; a synthetic fraction=1 is prohibited.
Certification must consume the returned trajectory and allow the explicitly
declared corridor contract, not silently reimpose exact straight-line geometry.
Audit any fraction/excursion/waypoint checks in certification before wiring.
Leave legacy behavior byte/semantic equivalent when the feature is disabled.

## Work packages and acceptance

### P0: Contract audit and fixtures, no simulation

Read current builder, retimer, route certifier, graph cache and scene composer.
Export all inherited thresholds and identify unsupported validator metrics.
Freeze six edge fixtures from at least two actual captured requests, including
at least one occupied scene: three reproducible straight successes and three
straight failures with Cartesian/fraction/continuity evidence. At least one
TRAVERSE and one INSERT are represented. Joint PORTAL_TRANSIT failures do not
qualify. Preserve exact endpoints, attachment, scene/ACM and reference path.
If fewer eligible fixtures exist, report insufficient evidence; do not invent
captured failures or launch multi-box motion to obtain them in this scope.

Deliver fixtures.json, policy.json, revision/install/dependency manifest and
an exact commands.sh before tests with external services. Clean runtime tree;
pin instrumented baseline and feature revisions. For A/B keep identical model,
scene, solver, retimer, call timeout and validator.

### P1: Pure implementation and behavioral tests

Required cases: straight-first success makes exactly one backend call; corrected
detour succeeds; exhausted bank has named refusal; radius and length caps;
nonidentity TF; degenerate segment; unsupported phase/orientation delegation;
NaN or wrong joint order; endpoint wrong IK branch; partial fraction with missed
endpoint; payload collision even when TCP is inside corridor; smoothing/retime
overshoot refusal; cancellation; late RPC response; scene change; cache policy
isolation; no graph edge added on any refusal. Every case has exact expected
call counts/state changes; text-presence tests are not acceptance.

All focused tests pass and zero new failing regression IDs against the pinned
baseline. No external services required for this stage. A feature-off adapter
test must preserve selected strategy, original waypoint construction and failure
codes for the same injected backend outputs.

### P2: Isolated MoveIt paired edge experiment

Run six fixtures x two strategies x three repetitions = 36 edge trials,
each capped at 10 s. Reset exact scene and robot state per trial. Alternate A/B
order by repetition. Record fixed RNG if controllable; otherwise label unfixed.
No robot execution, Gazebo or Isaac. Up to 30 minutes active service time
including readiness/teardown; startup bounded at 10 minutes. Stop on missing
capture; repair capture offline before consuming another matching case.

Report all 36 outcomes, success fractions by fixture, wall time, variant attempts,
maximum actual FK deviation, orientation error, endpoint error, minimum clearance,
joint margins and raw error classes. Failures cost 10 s in capped latency;
do not omit failures from aggregate comparison. Timeouts and finite-bank failures
remain distinct. Report successful latency separately.

Correctness acceptance: every successful edge meets all resolved constraints;
no invalid edge is returned; all three baseline-positive fixtures retain 3/3
valid outcomes. If baseline positives themselves do not reproduce 3/3, classify
this preservation gate as not_evaluated and report their actual outcomes.

Feasibility acceptance: at least two of the three baseline-failing fixtures are
recovered on all three bounded repetitions, while the contemporaneous straight
arm still fails on those same fixtures in all three repetitions. Otherwise no
benefit is established by this workload. This is a small deterministic regression
and capability gate, not a population reliability claim; N=3 cannot certify a
95% per-attempt success rate. Report mixed outcomes without additional reruns.

Efficiency is secondary: report capped latency and calls without promising a
speedup. Passing feasibility may justify added local cost if full-route selection
benefits later. If the finite detours fail, do not automatically widen the radius
or change orientation; close with the measured limit and a separate proposal.

### P3: Offline complete-route compatibility, conditional

Only after P2 passes, run the two source placement requests through the production
graph producer with legacy and bounded modes, twice each (8 Select calls max).
Keep complete candidate lists and order, 60 s route/2 s final certification,
request-frozen occupancy and all current execution contracts. Compare outcomes
and record whether recovered experimental edges were actually used. This is
offline plan-only, not online n=2.

Require zero new contract/collision/endpoint failures and at least one bounded
complete-route certified success using a detour, reproduced twice. Report legacy
outcomes as observed; claim improvement only if supported by the paired results.
If a detour edge cannot connect to a complete route, report edge-level benefit
only and leave production integration unaccepted. Missing inputs => not_evaluated.

## Stop conditions and deliverables

One implementation, one fixed waypoint family, one P2 matrix and optional P3.
No automatic widening, new optimizer, execution trial or master merge. Stop on
unsafe output, scene mismatch, incomplete failure evidence or resource limit.
Keep the existing default even if offline gates pass; a later reviewed online
integration task must address current RTF/handoff/release failures separately.

Deliver source/tests, exact policy and fixture hashes, per-call raw results,
timed joint trajectories, final FK/constraint validation, scene/certifier inputs,
comparison.json and verdict.md under
docs/status/evidence/cartesian_corridor/<campaign>/, plus the standard role note.
Verdict separately states implementation correctness, edge feasibility gain,
complete-route compatibility and runtime cost; no umbrella production-pass claim.

## Deferred TODO -- staged planning and execution checkpoints

- [ ] Evaluate state-conditioned staged planning with upstream backtracking,
  followed by whole-route validation before motion. Allow more positional and
  tool-orientation freedom during transport than insertion/placement; define
  tool-down tilt separately from J6 twist and whole-chain joint continuity.
  Evaluate execution checkpoints as a separate extension: measured state/scene
  refresh, safe stop, feasible continuation/retreat, and revalidation before
  resuming. Compare whole-task completion, dead-end frequency, planning latency
  and constraint failures, not just individual segment success. Before dispatch,
  specify the workload, repetitions, exact thresholds and capture matrix.
  Status: discussion backlog, not dispatched and not part of G1 acceptance.
  Requested by the user on 2026-10-16; discussion:
  `docs/agents/reviews/2026-10-16_1104_cartesian-planning-execution-discussion.md`.
