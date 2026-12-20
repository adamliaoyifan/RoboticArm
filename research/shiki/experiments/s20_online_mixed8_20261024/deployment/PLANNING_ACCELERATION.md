# Entrance and collision planning acceleration (2026-11-28)

The existing container CAD already includes its roof. Candidate box routes now
pass the hull, roof, side wall, doorway and occupied-box sweep constraints before
batched endpoint IK. Headings with no admissible entrance route never enter that
batch. Full-arm IK and CAD checks still apply to retained routes.

Both pick and place/return FCL checkers cache unchanged shape transforms and
moving-vs-active candidate pairs. Conservative world AABBs prune disjoint pairs
before narrowphase. Exact collider shapes, contact exemptions, first-hit order
and trajectory sampling remain unchanged. Committed boxes stay separate shapes
with cached static poses; no solid union fills their gaps. This reduces repeated
collision work, not collider count or model construction time. Pose changes and
activation/held-role changes invalidate the corresponding cache.

A recorded second-box replay passed with identical pick reference arrays and
place/return joint arrays. Both versions made 1390 CAD validation calls.
Place/return computation was 10.23 -> 9.01 s; CAD time was 4.76 -> 3.66 s;
including initialization it was 18.68 -> 17.47 s. This is one recorded case, not
a general speed guarantee. All eight candidate headings were admissible, so
this case showed no endpoint IK saving from entrance filtering. Model
initialization remained about 8.45 s. No motion or hardware IO was sent.

Seven regression tests cover both collision checkers (rotations, touching, pose
changes and activation/held changes) and the entrance builder (roof rejection,
blocked sweep and valid entrance). A separate native-FK comparison against the
original place checker matched 480 collision decisions and first-hit reports.

Measurements and input paths: `records/S20/planning_acceleration_20261128.json`
(relative to the shiki root). Existing s20-run commands use the optimization
automatically in newly launched sessions; motion speed parameters are unchanged.

## Static merge experiment reverted

The static FCL object merge was removed on 2026-11-28 after the recorded test
was slower (9.72 s vs 9.01 s computation). The pre-merge separate-object code
has been restored exactly, retaining transform caching, AABB pruning and the
pre-IK entrance-route filter. There is no active merged-mode switch. Historical
measurements remain in `records/S20/static_collision_merge_20261128.json`.

## Current stacked14 planning method

This is a task-specific anchor/template planner, not RRT or a search over the
six container faces. Supported placement anchors and two tool headings are
filtered by box route/door/hull constraints before endpoint IK. Batched Newton
LM solves use 35 iterations with position, rotation and joint-limit objectives.
Retained routes use Cartesian position interpolation and quaternion Slerp at
IK knots; the outside flip and direct joint return use joint-space interpolation.
PCHIP joint interpolation and retiming respect configured joint speed,
acceleration and margin limits. CAD/FCL checks the complete emitted reference,
and flip/Cartesian-line constraints are checked. Empty return compares direct
and lane-exit variants after required separation in the frozen release scene.

The task route already forces entry through the doorway; there is no five-face
search to remove. Closed-surface CAD is still necessary for the arm/held load.
In the separate replay, model initialization was 8.45 s, trajectory IK about
3.06 s, CAD about 3.66 s, endpoint filtering about 0.34 s. Persistent runtime
reuse and reusing verified scene-specific seeds/segments are more promising
next experiments than removing non-entry surfaces.

## Session runtime reuse and verified IK seeds (2026-11-28)

Stacked14 online_session now starts one preflight subprocess for its session
and closes it at session end/error. Replies use a dedicated file descriptor
so native CUDA stdout cannot corrupt the control protocol. Pick and place
retain separate model instances; nominal future actor slots are preallocated
and excluded from collision/occupancy queries until current. Each request
replaces measured start, source, held state, ground plane, committed prefix
and recording callbacks. URDF-content, calibration-text, catalog, task-option
and waypoint changes invalidate model reuse. The initial round still loads
models; reuse does not persist across separate s20-run invocations.

Only fully CAD/line/joint-validated segment controls enter a bounded IK seed
cache. Nearby poses on the same joint branch can start an 8-iteration warm
solve, accepted only after FK, pose-tolerance and joint-limit checks. Failed
warm solves fall back to the original seed and 35 iterations. All resulting
paths still run full CAD, attachment, line/flip, margin and retiming checks.
No cached collision result or trajectory is accepted in place of these checks.
S20_VERIFIED_IK_SEEDS=0 disables this seed optimization for comparisons.

With the same recorded observation replayed twice and accumulated planned
occupancy, cold preparation was 41.32 + 36.49 s; reused preparation was
31.65 + 10.56 s. Full session including teardown: 77.82 -> 44.13 s. Second
round place initialization was 9.009 -> 0.0036 s; 49 scalar IK nodes accepted
8-iteration warm solves and 20 used full solves. Placement, release index,
reference shape and CAD query counts were unchanged; maximum joint
difference was 0.0011 degrees. Both complete previews and 17 regression
tests passed. This is one offline comparison, not a hardware timing claim.
Record: records/S20/planning_runtime_reuse_20261128.json (from shiki root).

A separate session also replayed the two different recorded observations from
run_20261125_152354_255900 with the committed first-box scene supplied for the
second request. Both pick/place preflights passed, including different observed
ground planes; the second request reused both models. Second place setup was
0.0037 s and compute 7.28 s, with 49 successful short warm IK solves. Details
are included in the same runtime-reuse JSON record.

## Preflight wall-clock breakdown

Each stacked14 round prints total preflight wall time and percentages after
its preflight reply. This interval starts at the Preflighting status line and
includes session startup, grasp setup, imports/exports, pick and place model
initialization and compute. Recipe composition is measured separately. Fresh
perception, operator confirmation and physical execution are outside it.
Per-round preflight_timing.json and session result.json preserve the details.

Place compute has two alternative views: algorithm costs (candidate/routes,
endpoint IK, path IK, FK/CAD, interpolation/retiming, geometry/FK and residual)
and inclusive segment costs (outside flip, entry alignment, inside placement,
empty return and residual). Both include attempted/rejected candidates. Do not
add these two views or combine them with parent-level totals. Pick compute
also records observation, precontact, contact, lift and residual stage costs.
Reference motion durations remain separate. Twenty-one tests and a full
two-round preview passed; pick and place joint references were bitwise equal
to the run before instrumentation. Historical sample and exact timing scopes:
records/S20/preflight_timing_breakdown_20261128.json (from shiki root).
