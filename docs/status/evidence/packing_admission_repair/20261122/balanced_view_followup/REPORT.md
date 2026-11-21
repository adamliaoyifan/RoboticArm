# Balanced aim: finite two-sensor improvements with guarded routes

Generation7 completes the final frozen pose matrix without expanding it.
Four new refinements each ran once; all converged under actual limits/FK checks.
No runtime edit, simulator, physical motion, map update or score. Original deadline unchanged.

## Frozen comparison

The same240-floor/4350-volume/453-witness domains, actual pre-view map and
measured seed/model/CameraInfo were used. All five pose/mesh prefilter controls
completed before the larger-domain sensor phase. Optical/LiDAR use separate
origins/axes and current source-bound geometry; union masks are pointwise.

| Intent | Potentially visible unknown floor /228 | Unknown volume /4152 | Unknown volume gained/lost | Native |
|---|---:|---:|---:|---|
|baseline|124|3417|0/0|reference|
|half_plus_center_aim|180|3847|626/196|CHECKED_GEOMETRIC_CONNECTION|
|half_plus_eighth_down|194|3170|583/830|not_requested:paired_gate|
|half_center_center_aim|162|3610|477/284|CHECKED_GEOMETRIC_CONNECTION|
|half_center_eighth_down|176|2809|443/1051|not_requested:paired_gate|

The paired gate was frozen before native requests (>124 floor and>=3417 volume).
The453 historical witness does not rank intents. Native winner requests ran once
each with the original private full scene and whole-interior unknown guard;
both direct sampled paths were complete,199/201 checked states,0.333/0.019s.
Stable code/model/parameters/actual request scene identity matches qualified
positive/collision controls. The owned native child stopped, exit0.

The best candidate gains60 and loses4 unknown floor targets, gains626 and
loses196 unknown volume targets. Improving counts do not imply set inclusion.
No prediction clears unknown or supplies physical detection/whole-plan evidence.

## Engineering implication and remaining model qualification

Reducing standoff while retaining a less downward aim can address foreground
occlusion without the large upper-volume losses of the first partial matrix.
This is an input-derived camera intent, not permission to copy a historical
joint vector into code. Final native IK may choose a different branch; actual
measured map and motion admission remain authoritative.

The retained visibility adapter explicitly models own meshes and two furniture
boxes. It does not yet clip each sensor ray through the calibrated aperture.
Before runtime adoption, qualify that portal constraint: a projected target
inside FOV may still be behind an opening frame or side wall. Apply the check
to each actual sensor origin, preserve existing masks and exact losses, and
reuse these poses/routes rather than expand the pose search. The current
counts remain scoped to their declared occluder model; do not relabel them
physical visibility or silently retain them as qualified portal-aware gains.

A supported runtime policy must respect actual integrated sensor selection:
the balanced improvement uses LiDAR and cannot be assumed for RGB-D alone.
Use calibrated scene, actual CameraInfo, immutable measured joints, available
pre-view map and public priors; keep CPU/IK budget and failures explicit.
Avoid unused caches, hidden driver state, more actions or safety relaxation.
Independent floor metrology, actual observation gain, prepare/connection,
full cycle, original3 and mixed capacity remain open.
