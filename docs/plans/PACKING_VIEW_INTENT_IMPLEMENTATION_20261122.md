# Sensor-aware startup intent: qualify the opening, then implement a bounded selector

Generation8, eng/codex/gpt-6; PACKING-SEARCH-20261119 / ADMISSION-ROOT-REPAIR;
base3ec2fd7a86759abf137c7138cb5c5b976c8ea3d3. Continue original eight-hour
deadline2026-11-22T07:55:05+08:00. No simulator/controller/motion/live/scored run.
This is evidence-supported engineering; prior generations/verdicts remain intact.

## A. Complete model qualification before changing behavior

Reuse exactly generation7's baseline and four balanced intents, joint states,
sensor masks, actual pre-view snapshot and domains. No new pose or IK in this
qualification. For each optical/LiDAR origin intersect the segment to each
target with the calibrated aperture plane; require a crossing between origin
and target inside the convex opening polygon. Do not substitute camera origin
for LiDAR origin. Derive axes/corners only from the active source-bound scene.
Positive centre crossing, edge/tangent, side-frame rejection, endpoint before
portal, reverse direction, translated/rotated opening and nonfinite/degenerate
inputs are named controls with analytic expected results. Save exact masks,
old/new differences, source identities and geometry/unknown-conditional counts.
No prediction changes occupancy. Native routes already qualified remain valid
as routes only; a visibility filter cannot turn them into observed coverage.

Use the original paired finite baseline criteria after applying the same portal
filter to every pose (>baseline unknown-floor and>=baseline unknown-volume).
If no guarded candidate qualifies, retain runtime and report the corrected
limitation; do not ship an unused selector or new default. If qualified, proceed
with the narrow policy below. Counts are not set dominance; save exact losses.

## B. Explicit runtime policy and available inputs

Optimize the existing single startup intent only when the selected observer
inputs are explicitly rgbd+lidar and observed-only initialization returned a
real complete snapshot. RGB-D-only/lidar-only, declared-empty and BUILDING-without-
snapshot retain the existing baseline with an explicit reason. No new map RPC,
automatic view, action, physical movement or native IK retry.

Return an immutable initialization context (epoch plus optional captured
snapshot) from begin_initialization and pass it explicitly to its consumers;
finish_initialization retains the same epoch/generation/provenance checks.
Do not add mutable driver state or a global cache. Move the existing before-view
GetPlanningScene read before intent selection, without adding a scene request.
Malformed/identity-mismatched inputs refuse before motion; unsupported heuristic
geometry may retain baseline with a recorded reason, never invent free space.

Candidate pool is explicit and bounded: original full-opening baseline, half-
standoff centred, half-standoff plus/minus quarter calibrated opening width;
the three near origins aim at the aperture centroid. Fractions define intent
sampling, not physical margins or completeness. At most four local refinements,
one per intent, all from the same immutable measured start. Actual bounds and
independent FK checks remain owned by StartupViewJointModel. A nonconverged
baseline keeps the original single-native-IK baseline path with recorded
uncertainty; it does not hard-gate reachability. Ordinary alternative
nonconvergence excludes only that local hint. Invalid claimed solutions refuse.

Predict both actual sensor FOVs, calibrated portal passage and occlusion from
the source-bound own collision meshes plus public scene primitive boxes. Use
the existing ROS-free STL decoder, not a new trimesh runtime dependency. Model
omissions (including source-containing sensor housings and unsupported static
shapes) are explicit. Final native collision authority includes complete shapes.
Only current active unknown cells may supply information-gain scores; known
free/occupied stay measured evidence. Derive a deterministic sparse lattice by
increasing integer stride until its bounding grid has<=1200 targets, saving keys
and exact denominators. Floor is the sampled iz=0 subset. This is a bounded
heuristic, not map coverage or packing capacity; the cap controls compute cost.

Compare each converged alternative against the same baseline: strictly improve
predicted potentially visible unknown-floor count without decreasing unknown-
volume count. Rank passing alternatives by floor, volume, measured-start joint
travel, fixed order; otherwise keep baseline. Record both gained and lost keys.
Do not use the historical453-witness, a future/current-undetected box size,
simulator entity/mesh or historical joint vector. A CPU-limited prefix is not a
complete search. Entire local selection/refinement plus the existing one native
IK call shares the existing10s allowance; on exhaustion refuse before another
RPC rather than renewing the timer. Final winding uses the original measured
start. Existing guarded MoveGroup/explicit invalid-plan handling stays unchanged.
Native IK may choose another physical branch; record that uncertainty and do not
claim the hint's predicted visibility necessarily occurred.

## C. Structure, failure boundaries and verification

Keep geometry/occlusion math in a focused ROS-free helper and stateful orchestration
in a small startup-intent module; startup_observation wires selection to its
existing IK boundary. Initialization owns the pre-view snapshot lifecycle; driver
passes context and retains final native/motion ownership. No general planner
framework, new ROS IDL, another enumerator or inactive cache.

Controls must exercise actual policy/driver boundaries: portal math including
changed frames; analytic ray/box/triangle with conservative broad phase; real
archived masks; rgbd/rgbd_lidar/lidar source isolation; snapshot geometry/epoch/
scene identity; no snapshot; nonfinite data; missing/shuffled joints; baseline
and alternative nonconvergence; false claimed refinement; count gain with upper
loss retained baseline; qualifying gain selected; original measured-state winding;
shared timer exhaustion; one native IK/one requested action/unchanged guard on
the happy path; native/guard refusal cannot trigger an alternate intent.

Use one archived G11 engineering fixture through the actual runtime selector,
checking reproducible target, keys/counts, model/config/scene identities and
selection wall time. Selection+refinement must leave positive time in10s;
minimum one real-fixture timing, no reliability claim. Verify source/installed
behavior equivalence and build/install byte checks. If the emitted hint is not
equivalent to an already qualified native endpoint under identical model/scene,
allow at most two private10s plan-only requests (each once) for the actual emitted
intent; existing healthy/collision controls reused only by stable code/parameter/
scene identity. No motion/score. Unsupported or failed live paths remain
not_evaluated, never relabelled pass by unit tests.

## D. Budget, deliverables and closure

During engineering runtime-fixture verification, at most four local refinements
per selector invocation; allow one successful archived fixture and one source/
install equivalence invocation, plus focused synthetic behavior tests. At most
two new native plan requests; zero map acquisitions/admission calls.2 owned
processes,8GiB aggregate target,2GiB evidence,20min/static stage,90s/native command.
Preserve original resource deviations; no retroactive authorization. Do not
repeat historical all-domain/large native acquisition suites.

Evidence root
docs/status/evidence/packing_admission_repair/20261122/view_intent_implementation/.
Save exact scripts/commands/exits, before/after controls, inputs/failed attempts,
raw native artifacts if needed, source/build/install identities, per-intent
scores/omissions/timing, report/summary/seal and role note. Update closest docs
and regression skill with demonstrated failures and prevention. Commit only
owned changes. Physical floor-source metrology remains independent; no clearing
occupied or relaxing unknown/support/release/margins. New live acceptance needs
its own fresh frozen task. This generation alone cannot certify capacity or
whole-user-goal completion.
