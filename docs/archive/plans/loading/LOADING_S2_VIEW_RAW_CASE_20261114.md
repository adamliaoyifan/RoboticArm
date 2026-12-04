# Raw pickup replay before full-model active-view qualification

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-RAW-CASE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: a07631484813ed2ee401b745025eadcebfa5f231
- depends_on: S2-VIEW-CYCLE-INTEGRATION,S2-CONTACT-SUPPORT-INTEGRATION

## Scope and decision

The healthy O floor/floor/stack job14 passed; its active-view recovery was disabled.
Before spending a full-model triggered run, replay the three exact selected raw
pickup acquisitions through unchanged production component/top/suction/contact
proposal/observation-assessment functions. Add declared offline depth dropout
workloads only. Do not change perception, planning, packing, margins or defaults.
No Gazebo run, live motion, physical calibration or whole-owner recovery claim.

Use acquisition manifests pickup_acquisition_1..3 under
docs/status/evidence/loading_tolerance_go/20261114/o_three_box_14/driver.
Validate raw hashes. Exact integer stamp, camera info, dominant nonzero instance
mask, highest-confidence/largest bbox and static robot URDF plus bracketing TF
are required; no latest/nearest TF substitution. The archived top domain is the
unmodified control. Use the node's actual ComponentConfig and DynamicTopConfig
(normal_tol_deg=20), and original contact model without tuning.

Matrix: each acquisition has one unmodified control and six fixed missing-depth
patterns: pitch32/48pixels crossed with square side8/16/24pixels. Pixel-grid phase
is fixed to image origin; holes apply only inside the acquired instance region.
Only set existing depth values to zero. Keep segmentation, acquisition transform,
RGB and independently archived measured box/support context fixed. These are
counterfactual boundary tests, not a fresh full detector result or sensor error
distribution. If top fit changes, record its measured rectangle/normal separately
from the frozen detection control. No truth/mesh geometry enters algorithms.

Run ordinary production target-guided contact proposals with a centred tool hint
derived from the observed plane and frozen box pose,4096 centre checks and up to2
proposals; these are explicit diagnostic work bounds. For actual unresolved
proposals, run production assess_pickup_observation and proposal sampling with
explicit diagnostic optical bounds0.1..3m,15/30deg,4azimuths,1/1.25distance,16cap.
These proposals have not passed actual owner/native collision checks. Do not
fabricate SEARCH_INCOMPLETE or a complete runtime receipt.

## Acceptance and procedure

One deterministic pass of21cases, not an estimate of per-box reliability. Require
3/3 controls to resolve acquisition-stamp TF and reproduce archived domain basis,
grid and support (numeric basis tolerance1e-10, support byte equality). This
tolerance checks replay numerics only. Require21/21 case boundary outputs, original
hashes, input arrays, exact configs, stage timings, contact and gap reasons and
capture status; failures remain durable before another attempt. Product source
hashes before/after must match. Imports must resolve to build38 install-production.

Triggered-case readiness is separate: >=1actual production unresolved proposal
with CONDITIONAL_OBSERVATION_NEED and >=1camera hypothesis; zero samples means
not_evaluated, never active-view qualification. Report all component/top failures
as their own stages. A baseline mismatch is replay-incomplete and must be located
before treating injected outcomes as faithful to the archived run. No success-rate,
route efficiency, hardware error or full-model recovery conclusion.

Procedure: retain runner under the evidence root, execute
scripts/production/run.sh /usr/bin/python3 <root>/replay.py --output <fresh-run>.
The runner refuses an existing output directory, checks exact bytes and writes
case summaries in finally paths. Archive each used CDR, static URDF/model and
production module hashes. Diagnostic script changes get a new numbered run.
Maximum characterization wall time20minutes; no simulator budget consumed.

## Required capture

|Boundary|T1|Failure trigger / T2|Window / replay|Cap|
|---|---|---|---|---|
|raw acquisition/TF|stamp,frame,hash,exact chain and bracketing times|missing hash/input/TF|selected frame plus recorded1s TF window;CDR/NPZ/JSON;runner|16MiB/acquisition|
|component/top|input counts,reason,rectangle/basis,time|any refusal or control mismatch|one input/output;depth,mask,TF,labels,configs;NPZ/JSON|8MiB/case|
|suction/contact/gap|support hash,accepted/rejected counts,actual proposals,gap counts|unresolved/exception|same acquisition;domain/view CDR,contact/assessment JSON|8MiB/case|
|revision/control|revision,dirty state,import paths,source before/after|drift/capture missing|whole finite unit;JSON/log/runner/summary|32MiB|

Total320MiB/run,640MiB retained characterization; compressed arrays/CDR where useful.
No cleanup of failed evidence. Timings include diagnostic capture and are not a
production benchmark. Missing replay artifacts mean incomplete evidence.

## Packing feedback retained separately

User reports a loose three-box arrangement and expects deep-first stacking before
outward expansion. Current _candidate_sort_key starts with lower support layer,
then deeper centre; architecture explicitly describes flatten-first. Run14 modes
were explicitly floor/floor/stack. This is a source-established policy mismatch,
not proof of why each observed gap arose. Later strategy review must separate
generation/ranking, geometric admission and actual route rejection; do not change
candidate order as part of active-view qualification.
