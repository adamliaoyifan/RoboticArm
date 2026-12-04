# Coupled RGB-D/LiDAR qualification before changing the startup viewpoint

Generation5, eng/codex/gpt-6, PACKING-SEARCH-20261119 / ADMISSION-ROOT-REPAIR.
Base7238b245359c0e11aed372c52fc7b7a0f9449676. Original eight-hour deadline
2026-11-22T07:55:05+08:00 unchanged. No runtime edit, new IK refinement/native
request, simulator, action, map update or score in this generation.

## Decision and fixed workloads

The camera and LiDAR share the wrist. Check whether the four floor-biased
intents plus the sealed whole-opening baseline trade optical visibility for
lost LiDAR visibility. Reuse exactly their converged joint vectors and camera
targets; no new seed or pose search. Source-bound actual URDF FK supplies the
livox_frame origin/axes. Use official Mid-360S specifications for its typical
360-degree horizontal and -7..52-degree vertical FOV,0.1m blind zone; visibility
inside a nominal FOV is only geometric prediction, never detection/free proof.
Save source URL/date/parameters and compare one retained measured LiDAR cloud's
directions as a frame-convention compatibility check. Do not read sim sensors,
physics meshes or entities. Missing/ambiguous frame evidence stops interpretation.

Use two explicit domains from the same archived active geometry: the prior240
sparse-floor points, and all active voxel centres at ix/iy/iz multiples of5.
Save every integer key and its exact target coordinates before comparison;
the latter domain is not all cells or legal packing centres. The separate453
unknown witness is diagnostic only. Actual depth-Z filtering applies to optical
projection; LiDAR uses angular/radial eligibility, not optical-Z thresholds.

For each sensor and pose save eligibility, own-mesh/two-public-box occlusion
masks, floor/volume/witness counts and RGB-D/LiDAR union; same-denominator set
gain/loss and per-height results against baseline. Sensor union is not the sum
of counts. Unknown/material/real clutter remains unmodelled, no cell changes.
Independent camera and LiDAR origins must not be interchanged.

## Geometry qualification and performance

Keep the qualified exact segment/triangle adapter, but use a conservative
mesh-local AABB prefilter to avoid needless triangle work. Include tangencies
in the prefilter and expand bounds only to adjacent floating-point values;
this is arithmetic containment, not a physical safety margin. Before the larger
domain, compare filtered versus unfiltered intersection masks on all5 poses
and the prior693 camera targets, plus analytic forward/parallel/edge/inside/
zero-length/translation controls. Require exact mask equality; stop on mismatch.
Each comparison runs once, no reliability inference. This diagnostic optimization
does not change the collision checker or native route certificates.

## Interpretation, resources and handoff

Report whether a previously native-guarded partial intent improves the predicted
sensor-union floor metric without silently describing volume/FOV losses as gains.
A floor gain does not establish global dominance; show losses and prospective
stage applicability. If no robust choice is supported, retain current runtime
and record the cause/next missing input. A runtime selector needs a separate
explicit policy, ownership, compute budget, final native authority and tests;
do not ship historical joints or a witness-specific rule.

Maximum5 reused poses,0 refinements,0 native requests/acquisitions/admission calls;
2 owned processes,2GiB target RSS,1GiB new evidence,20min/static stage. Exact scripts,
argv, versions, source identities, failed attempts, result masks, timing, report,
seal and role note under
docs/status/evidence/packing_admission_repair/20261122/coupled_view_followup/.
Prior seals verified read-only. Original resource deviations and historical
product verdicts remain unchanged. No whole-goal or live acceptance claim.
