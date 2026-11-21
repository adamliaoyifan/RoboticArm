# Camera viewpoint diagnosis within the existing startup action budget

Owner eng/codex/gpt-6; PACKING-SEARCH-20261119 / ADMISSION-ROOT-REPAIR,
generation3; base `fbec90acf4a96d70df29cbe946a9b30e6558ce77`, no dependency.
Continues the original user eight-hour goal, deadline2026-11-22T07:55:05+08:00.
No new live/score/Gazebo/controller/physical action/map-write authorization.
Generation2's passing seed optimization is retained, not relabelled a complete
viewpoint repair. Missing floor metrology remains an independent dependency.

## Decision to make

The existing camera intent fits the whole opening into the image but puts
244/453 diagnostic unknown centres behind the public robot-pedestal prior.
Determine whether a different camera origin can improve useful predicted view
while preserving whole-opening framing and obtaining a guarded full-arm route.
If this finite domain fails, report the exact limitation rather than declaring
global infeasibility or moving safety thresholds.

## Inputs and boundary

Read G11 coverage1's exact CameraInfo, request seed, expanded URDF/SRDF,
GetPlanningScene response and original MoveGroup unknown-interior guard.
Validate scene config and robot mesh bytes against G11's frozen-file manifest.
Match the recomputed baseline camera target to the archived target within
1e-9m/rad before interpreting alternatives. Reuse the previous qualified
segment/triangle adapter and native controls only with equal implementation,
model and scene identities. Preserve all failed execution attempts.

Do not read simulator entity pose, physics mesh, box catalogue or future
sequence. The453-unknown witness is an offline diagnostic workload only.
Also evaluate a frozen sparse floor-domain grid: ix=0,5,10,... and
iy=0,5,10,... from the75x99 snapshot grid, keeping only active floor cells,
target Z at the lowest voxel centre. This is an intent-visibility metric,
not observed free space, support or packing-centre capacity. Neither that
witness nor a historical joint vector belongs in runtime.

## Fixed first matrix and metrics

Five camera intents, once each: baseline, plus/minus quarter aperture width
along its horizontal axis, and plus/minus quarter aperture height along its
vertical axis. Aim at the calibrated aperture centroid with its actual up
axis. For each offset, find outward standoff by bounded scalar expansion and
bisection so all four opening corners have positive optical Z and lie within
the actual image pixel bounds. These fractions define a diagnostic sampling
domain, not physical safety margins or a production policy.

Refine once from the same immutable measured start with the generation2 model;
use actual URDF bounds and numerical FK residual≤1e-6m/rad. For every case
record camera pose, projected corners, standoff, solver/FK/limits, robot and
public static-prior occlusion, image/depth-valid target counts, predicted
visible floor/witness counts, generation/refinement/visibility timings and
retained geometry identity. Use candidate-specific FK for every robot link;
do not keep the old robot cloud fixed when the arm changes configuration.

Controls: qualified analytic ray controls, exact baseline intent, and the
source-bound real-robot seed witness are positive references. An unconverged
IK is not a valid camera command. Predicted visibility excludes unmodelled
environmental objects and is never permission to update occupancy.

## Native boundary and branching

Freeze the five-cell output and digest before native requests. Rank converged
cells by predicted visible sparse-floor count descending, measured-state
joint travel ascending, then deterministic matrix order. The453-witness
metric does not rank runtime-like intent quality. Test at most the top three
distinct intents with the unchanged private full scene and original guard,
one request each,10s native budget/request. Reuse the prior positive/explicit
collision controls only if connector, libraries, model and scene identities
match; otherwise stop for a new control allowance. No hidden retry.

This generation permits zero to three plan-only requests, not motion. A path
must have success=true and complete=true; a timeout is unknown, not
unreachability. No minimum success rate is claimed from this finite AND of
controls and individual cases. No usable case means `not_found_in_tested_domain`.

If no framing-preserving intent improves the baseline and is motion-qualified,
identify whether camera-origin feasibility or whole-opening framing binds.
Do not silently add partial-FOV candidates, more IK seeds, views or actions;
write a distinct bounded follow-up decision. Runtime behavior changes require
an explicit evidence-backed implementation plan rather than another driver
fallback. The goal includes diagnosis when the correct repair remains uncertain.

## Limits, evidence and completion

At most five pure IK refinements and three native plan requests;2 owned
processes,2GiB target RSS,1GiB new evidence,20min per static stage,90s per
native command. Keep original wall deadline. No admission calls or native
map acquisitions. Stop on missing input/identity or an exhausted declared
matrix; no new grid/domain extension without recording the new decision.

Evidence root
`docs/status/evidence/packing_admission_repair/20261122/viewpoint_followup/`.
Keep inputs/digests, exact code+argv/exit/streams, per-case results, timings,
matrix freeze, raw native request/response CDRs, manifest, report and role note.
Zero simulator/controller leftovers; only the owned native planning child may
be started/stopped. Verify both older evidence seals read-only. Completion of
this diagnostic generation does not certify original3, capacity, deployment
geometry, prior resource compliance or a full repair of the overall goal.
