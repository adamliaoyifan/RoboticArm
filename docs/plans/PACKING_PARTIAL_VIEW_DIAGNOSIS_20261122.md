# Floor-biased partial-opening viewpoint diagnosis

Generation4, eng/codex/gpt-6, PACKING-SEARCH-20261119 / ADMISSION-ROOT-REPAIR.
Base833524a8404cb3c650b68f85f67f7730db7834f1. Original deadline remains
2026-11-22T07:55:05+08:00. This changes the diagnostic domain explicitly after
the five whole-opening intents found no improvement; it does not change runtime.

## Question and fixed domain

Can a closer, floor-biased single camera intent reduce public-prior/own-arm
occlusion at the cost of partial opening framing? Compare baseline reuse and
exactly four new intents; one pure measured-seed refinement per new intent.
Opening centroid C, outward normal n, horizontal axis h, vertical axis v,
width W, height H and full-opening standoff D come from the already identity-
checked calibrated scene and actual CameraInfo. Each new intent aims at
C-v*H/4. Origins, in matrix order:

1. C+n*D/2.
2. C+n*3D/4.
3. C+h*W/4+n*D/2.
4. C-h*W/4+n*D/2.

These fractions define a finite experimental domain, not safety margins or
production constants. Baseline reuses the sealed generation3 record exactly;
all four opening-corner projections are recorded even when outside the image.
No unrecorded extra seed or automatic domain extension is permitted.

## Inputs, metrics and controls

Use the exact prior G11 CameraInfo, measured joint seed, URDF/SRDF, calibrated
scene and two public planning-scene boxes with complete object/primitive
transforms. Check current source/model/scene hashes and both prior seals.
Never read simulator entities/physics mesh, box catalogue or future sequence.
Own-link geometry follows each candidate FK; old measured robot clouds are
not static occluders after a joint change. Omitted housing primitives remain
explicit in the visibility model; native safety includes them.

Reuse the qualified analytic ray controls and frozen240-point sparse active-
floor domain. Record visible/image/depth-valid counts, per-object/link blocked
counts, full masks, projected aperture corners, independent FK/limit residuals,
joint travel and wall timings. The453-point historical witness is diagnostic
only and does not rank intents or enter runtime. Predicted visibility cannot
clear unknown or establish actual coverage/packing capacity.

Each new refinement must satisfy actual bounds and independent FK error
<=1e-6m/rad. Nonconvergence is not unreachability. Freeze results/digest before
native work. Rank converged improvements above baseline125/240 by floor count,
then measured-start joint travel, then matrix order. Fewer than one improvement
means no native requests and a bounded negative result.

## Native and implementation boundary

At most two top improving intents, each one unchanged private full-scene
connection request with original unknown-interior guard,10s native allowance.
Reuse prior healthy/collision controls only after equal connector/library/
model/scene identity checks. Otherwise stop before new native work. Require
success=true and complete=true; timeouts remain unknown. Keep raw request/
response CDR, actual mapped libraries, process exit and teardown evidence.
No simulator, controller, action, physical motion, map write or scored unit.

A motion-qualified prediction may justify a separate narrow runtime plan;
it does not by itself choose a robust policy. That plan must address reusable
selection ownership, current unmeasured-box startup ordering, actual planning-
scene inputs, local-compute/IK deadline, final single native IK and guard,
behavioral controls and documentation. Do not ship a historical joint vector
or offline witness-specific rule. No new runtime modules or source edits here.

## Resources and completion

Maximum4 new pure refinements,2 native requests,0 admission calls and0 map
acquisitions;2 owned processes,2GiB target RSS,1GiB new evidence,20min static
command ceiling and90s/native-command ceiling. Retain original resource
deviations rather than retroauthorizing them. Save exact scripts/argv/exits/
streams/results, matrix freeze, seals, report and role note under
docs/status/evidence/packing_admission_repair/20261122/partial_view_followup/.
One execution per cell supports finite comparison only, no reliability claim.
Success of this investigation means a valid decision with explicit limits;
the broader user goal remains unproven until its own completion audit.
