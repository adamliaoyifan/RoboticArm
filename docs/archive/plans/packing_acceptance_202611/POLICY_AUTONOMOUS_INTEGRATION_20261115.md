# Autonomous full-model integration execution

- author: codex/gpt-6
- status: frozen for first O RGB-D run
- revision: c6f8c3281afce67ceaaf4aa1041ebae1ef8644c1
- plan_revision: d255a4f7

## Workload and exact procedure

Use integration_manifest.json under docs/status/evidence/policy_atlas_sensors/20261115
for exact six commands, build receipt, environment and 180/600/2700s budgets.
Order observer/rgbd first, then observer/lidar, observer/rgbd_lidar, then grid_g
three modalities. Inspect and preserve each failure before next scored attempt;
no source edits during scored work. Each run is a fresh scene, explicit empty
initialization once, three carryon mesh boxes, no caller slot or floor/stack
intent. Current floor-first/deep-first policy chooses all targets.

## Acceptance

For EACH of six combinations: root and driver THREE_BOX_PASS; exactly3 typed
Action terminal status4/success/COMPLETE/motion_terminal/no retained payload;
exactly1 initialization, same epoch and correct selected owner/native2cm;
zero recorded forbidden moving collision/penetration pairs with >=1 loaded
reference pose per box; original sensor/map/prepare/trajectory/controller/event
artifacts joinable and hash-valid, >=3 native departure certificates; qualified
model-bound Atlas traces separately distinguish actual use/fallback; capture
complete, teardown0 and no residual processes. Every expected box must yield a
sample, otherwise not_evaluated. No stacking requirement and no inferred
success-rate/SLA; finite functionality only. Envelope excess independently
pass/fail/not_evaluated, no generic perception or tolerance edits to pass it.

For each selected modality require >=1 positive actual native integration
receipt (both in mixed); absent modality must not be an OCC subscription.
Synthetic15Hz component results are not an end-to-end fusion-rate qualification.
Record actual cadence/drop/stage observations without a new latency threshold.

## Capture and inspection

Inherit exact T0/T1/T2 boundary dump matrix from
LOADING_O_MIXED_FULL_MODEL_20261114.md: per-box native boundaries and original
selected perception windows, final512MiB sensor snapshot,25s failure hold,
separate physics reference, gzip/CDR/JSON. Per-run4GiB, six-run24GiB retention;
no overwrite or automatic failure deletion. Existing action/capture/teardown
health gates apply. Missing required data means incomplete evidence.
Run loading_tolerance_go/20261113/audit_run.py and review_sampled_containment.py
read-only after teardown; prior review_job.py's explicit actual_stack gate is
historical and MUST NOT gate this autonomous workload. Report other typed
contact/source/native gates and layer/depth placements individually.

## Remaining campaigns

Capacity workloads seeds0/1/2 have frozen64item catalog sequences and source
profile/catalog bytes. No capacity score starts until three-box entry is
validated and capacity retention/geometry-stop audit is separately frozen.
Atlas comparative replay still lacks controlled planner seed and full16strata;
current native/FK results are prerequisites, not contribution acceptance.

## Generation2 continuation

First autonomous observer/rgbd attempt0completed/SEARCH_INCOMPLETE, preserved
at observer_rgbd_auto01/REPORT.md. Diagnosed candidate membership/contact budget
starvation, repaired at 316d2c250f2cfca1e52a0fd2f4d7841f5f3db83c. Source151/installed151/native24 pass.
Use integration_manifest_g2.json exact commands and build_p4_fair01; first retry
folder observer_rgbd_auto02. All physical/functional gates and limits unchanged.
No collision margin or estimator changes. Missing modalities remain not_run.

## Generation3 continuation

Observer/rgbd02 completed2; third search incomplete, no third motion. Retention
reserved central stack before available floor alternatives, deterministic
counterexample preserved. Fix dc781a72, source67/installed67 behavioural controls.
Use integration_manifest_g3.json/build_p4_layer01, observer_rgbd_auto03. Interior
reservation layer then existing clearance hint then centrality; deep execution
priority, all native/collision/deadline caps unchanged. No physics relaxation.

## Generation4 continuation

Observer/rgbd03 completed1, second local branch search incomplete. Corrected
full-pose hint c7ac42d5 alone did not resolve offline native rejection. Added
same-frozen-scene world-box overlay at daf5126e; source135 plus provider control,
installed136 pass. Two replayed original probes fail and two corresponding new
nominal-admitted targets pass local checks; whole-chain success remains unproven.
Use integration_manifest_g4.json/build_p4_scene01, observer_rgbd_auto04. No changes
to margins, payload limits, release height, perception or collision authority.

## User scope supersession: O only, G frozen (2026-11-15)

G-specific development, acceptance and capacity runs are paused by the user.
Follow G_BACKEND_FREEZE_20261115.md for the frozen baseline, evidence limits
and active O-only matrix. Earlier six-mode requirements are historical and
are superseded only as to backend scope; O gates and evidence rules remain.
O+RGB-D autonomous04 passed functionally; third sampled enclosure coverage
failed separately. O+Livox-only and O+mixed remain unexecuted.
