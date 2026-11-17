# S2 active pre-pick observation refinement

- status: draft for staged implementation; not a runnable scored task
- parent: LOADING-TOLERANCE-GO-20261113
- source_review_revision: 4fcdedbddfe38a8c36699c9ff5c445079b183c47
- user_confirmed: decision-relevant gaps, configurable view-motion budget, conditional unique association
- pending_independent_decision: post-seal automatic loaded-recovery scope

## Confirmed behavior and correction to the parent draft

Keep the O route first and retain separate functional/physical-coverage verdicts.
An undecidable but potentially useful suction candidate may justify bounded
additional observation when actual contributing data localizes the gap and a
feasible view predicts useful coverage. Do not require proof of the missing
pixels' cause before observing. Predicted coverage never authorizes suction or
fills support. Pure IK failure, backend failure or exhausted search alone are
not such gaps.

The user explicitly selected configurable limits with production defaults after
measurement. Therefore the earlier parent draft's fixed two-view bound is
superseded for active-view development. Each experiment must explicitly set
max_extra_view_motions and total recovery budget; log their actual values.
The normal initial view is excluded. Count every dispatched additional motion,
including a failed or cancelled action, toward the bound. Planning-only proposals
do not consume a motion unit, but share the finite recovery time/work budget.
Never reset the per-box count on a prepare retry. Zero disables extra motions.
Do not adopt a production default from a single successful simulation.

Stationary box association is conditional and unique using measured geometry
and image evidence, not ID equality alone. Ambiguity retains acquisitions
separately and does not authorize fusion. Existing real data cannot establish
absolute body/pose error; do not invent such a matching allowance.

## Source-established gap

The current preparation receipt distinguishes stages but deliberately establishes
no view benefit. Contact generation discards failed footprint locations after
its bounded search. DirectedSuctionContext retains measured support and height
samples, but no camera-view record. The evaluator receives exact depth, mask,
intrinsics and optical_to_world; SuctionInputCapture optionally archives those
inputs. That disk archive is diagnostic, not a runtime authority. The simulator
driver separately receives CameraInfo/images; taking its latest metadata would
not prove a match to the selected historical detection.

## Development order

1. Add a perception-owned immutable acquisition-view record from the same
   depth/mask/intrinsics/TF join that builds the top domain. Reuse the existing
   bounded acquisition history and selected-frame ownership. Preserve sensor
   optical frame, integer acquisition stamp, actual image size/intrinsics,
   world_from_optical, instance mask/raw depth or a lossless queryable equivalent,
   source hashes and contributing domain binding. Absence is explicit and does
   not revoke an otherwise admissible ordinary plan. No estimator thresholds,
   support filling, calibration uncertainty or geometric margins change.
2. Expose a read-only source-bound runtime query for this record. Requests name
   the exact acquisition/domain, never latest. Wrong/expired identity cannot
   substitute another frame. Keep diagnostics under existing evidence paths;
   no file polling, GT/catalog dimensions or simulator reference online.
3. Retain bounded failed-footprint probes as undecidable proposals, distinct
   from accepted ContactProposal/to_message permissions. Localize their
   unproven support in the observation plane. Require the acquisition evidence
   and an otherwise relevant admitted placement before requesting a view.
4. Generate camera proposals around the measured face, using actual intrinsics,
   range semantics and optical/tool transforms. Sampling angles/distances are
   declared search parameters, not calibrated error bounds. Predict visibility
   of the localized need, then check full robot path with the pickup box and ULD
   present. Never certify motion from a camera point alone.
5. Execute extra views in orchestration, while empty and before suction;
   preparation remains motion-free. Re-arm raw capture for every acquisition.
   After settling, associate the same stationary box uniquely from measured
   evidence. Measure information gain on the same requested footprint/region,
   not unaligned global support-cell counts. Revalidate original placement/grasp
   proposals from actual current joints before changing the goal. A refused
   view/ambiguous association/no useful evidence cannot create support; continue
   only within the remaining explicit count/time budgets and decidable choices.
6. Native behavioral tests first, then one owned O full-model integration
   campaign. Force relevant gaps with clearly labelled synthetic sensor/input
   fixtures; retain original failing acquisition and all view paths. A healthy
   three-box run that never needs a view does not certify recovery. Choose
   production defaults after measured count/coverage/timing observations.

## Acceptance that successor tasks must freeze before claim

Each stage's exact commands and test matrices must be frozen separately. Cover
same-acquisition transport and expiry, absence without breaking healthy plans,
wrong TF/stamp/frame, useful view, collision-blocked/unreachable view, no gain,
count preservation across retries, zero/positive configured count, deadline,
same box with changed instance ID, ambiguous association, actual-joint reprepare
and unchanged original placement where feasible. Verify no motion for IK-only,
backend-only or budget-only failures. Every extra motion has a native path and
terminal result before the next prepare request. Retain the suction relationship
once sealed; no post-seal automatic replanning is authorized by this draft.

Per constructed mechanism require at least one triggered sample, exact expected
verdict and evidence; otherwise not_evaluated. AND conformance is not a production
reliability rate. Missing raw data, ambiguous identity or unexecuted motion must
not be described as a successful view recovery. Preserve complete failure
boundaries before teardown. Final acceptance still includes full O/G three-box
workloads and the wider parent requirements, not merely this interface unit.

## Pointers

- docs/agents/reviews/2026-11-17_2320_legacy-2026-11-13-loading-plan-interactive-review.md
- docs/status/evidence/loading_tolerance_go/20261113/S2_SEARCH_EVIDENCE_REPORT.md
- src/luggage_perception/luggage_perception/suction_patch_evaluator.py
- src/luggage_perception/luggage_perception/directed_suction_quality.py
- src/luggage_perception/luggage_perception/suction_input_capture.py
- src/luggage_perception/luggage_perception/frozen_suction_observation.py
- src/luggage_planning/luggage_planning/joint_operation/candidates.py
- src/luggage_gazebo/scripts/joint_operation_sim_driver.py

## Implemented prerequisite -- b412ed64

The runtime camera-evidence record and exact-source query now exist and passed
their scoped tests/native regression/build/installed-byte gates. Depth, region,
intrinsics and acquisition-time TF are source-bound; this does not yet provide
new RGB pairing, active views, observed gap probes or same-box association.
Optional camera-only conflicts/eviction preserve independent quality evidence.
The earlier source-gap section describes the pre-implementation audit, not the
current absence of the new service. Next development begins at gap probes and
their source-bound consumer, then proposal/motion/association integration.

- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_EVIDENCE_REPORT.md

## Implemented prerequisites --72e94988 /de9a3487

Undecidable contact probes and exact-acquisition raw-gap assessment exist with
explicit-budget camera hypotheses. Native core derives the URDF mount, preserves
private O/static scenes/pickup obstacles and requires IK/connection/timed native
certification. A real limit-control exposed knot-only checking; continuous
velocity/acceleration extrema now close that defect. See S2_VIEW_PROPOSALS_REPORT
and S2_VIEW_MOTION_REPORT for exact scope and original failure evidence.

Items1–3 are implemented. Item4 has a native core and synthetic conformance,
but actual O/static owner wiring remains open; it is not a full S20 witness.
Item5 dispatch, terminal settling, acquisitions, unique matching, actual-joint
reprepare and persistent per-box budgets remain open, as does item6 full-model
triggered integration. No S2/parent completion claim.

## Implemented O owner prerequisite -- 8060eabe

Item4 now has the actual O prepare owner service: exact retained failed probes,
raw acquisition, latest-map original-target admission, full static/O scene,
current start/source checks and independent typed view receipt. Native O/ROS
and original whole-operation regressions pass within their synthetic scope.
Full-model executed observation recovery is still open. Item5 controller
ownership/dispatch, terminal settling, new acquisition, conditional unique
association, region gain, actual-joint reprepare and per-box count/time remain
open. RGB pairing/candidate completeness must be reviewed before matching.
No production extra-view count or hardware uncertainty default is selected.

- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_OWNER_REPORT.md

## Execution progress checkpoint -- 2026-11-13T19:27:37+08:00

`9f0e64af57d5ce66a3be11eac021dd814b0db2da` adds actual empty pre-pick view Action with independent O provenance,
current native recertification, shared terminal ownership, explicit durable per-box
count/time budgets and measured settling.291 scoped cases +215 install checks pass.
This does not complete item5/S2: new acquisition/association/gain/reprepare/default
cycle wiring and full-model triggered recovery remain open. A supplemental complete
O fixture fails before/after on the same suction/O-voxel pairs at retreat sample0;
its0.1m/default0.05m-margin profile differs from production. Preserve and qualify
profile/model parity; do not change generic perception from this counterexample.

- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_EXECUTION_REPORT.md
- docs/agents/eng/2026-11-13_1927_loading-s2-view-execution.md


## Full-model O checkpoint -- 2026-11-13T22:56:06+08:00

Frozen66022087/build25 run11 THREE_BOX_PASS, three actual complete floor/floor/stack Actions with same O epoch and observed revisions. Functional baseline acquired. First-box sampled physical enclosure FAIL+5.322mm remains open; zero recorded robot/loaded-box contacts within capture scope. Atlas contact seeds actually used; paired transit falls back online. No real accuracy inference or perception/margin fitting. Active-view continuation and G full chain remain incomplete. See docs/status/evidence/loading_tolerance_go/20261113/O_PROFILE_REGRESSION_11_REPORT.md. Extra-view count follows the configurable-limit refinement, not the original fixed-two draft.


## Acquisition transport integration -- 2026-11-13T23:08:35+08:00

cfd74904bf78780a331a10c95f01ab90ad685553/build26 now includes exact optional RGB and complete reported candidate pool in the coordinated production prefix,221install checks and187native conformance passes/5explicit skips. No matching decision or sensing/motion change. Next continuation boundary remains unique conditional stationary-box association, same-world-region gain, durable domain aliases, actual-joint original-target reprepare and default cycle wiring. See docs/status/evidence/loading_tolerance_go/20261113/VIEW_INPUTS_INTEGRATION_REPORT.md. Full-model3box success stays pinned to66022087/build25; no new-revision sim claim.


## Measured continuation core -- eeaad035

eeaad0352cc5b5a5f92497762e964b5b806d89fd/build28 implements explicit-policy
stationary measured RGB/depth unique association, fixed-original-world-footprint
measurement gain/loss and nonrenewing durable acquisition aliases. Finite gate:
247passed,2opt-in skips,56 association calls/66 captured cases;223install checks
and actual installed behavior smoke pass.2073build source files match. No
perception, collision margin or motion behavior changed. This closes only
S2-VIEW-CONTINUATION-CORE, not S2-VIEW-EXECUTION or whole recovery. Default O
owner/cycle still needs terminal view receipt -> new post-settle acquisition ->
association/gain -> independent contact admission -> original placement retained
where valid, reprepare from actual joints. Triggered native/full-model recovery
and G/O source/execution unification remain required. No new simulator run; the
three-box witness remains pinned to66022087/build25. The5.322mm sampled coverage
issue stays recorded separately, with no generic threshold widening or estimator
fitting. See docs/status/evidence/loading_tolerance_go/20261113/VIEW_CONTINUATION_CORE_REPORT.md.

## Original-target reprepare owner -- 2026-11-14T00:07:32+08:00

bf697dd6a58090483340ffff75bd724b130d7f9b/build30 completes read-only exact-owner continuation into ordinary O
preparation;354source and25installed behavioral passes,226install checks. Runtime
actual terminal/settle forwarding,new acquisition,original-budget alias adoption
and default dispatch remain required before a triggered full-model recovery claim.
Only S2-VIEW-REPREPARE-OWNER closes. No changed perception/margin/packing policy;
run11 stays at66022087. See VIEW_REPREPARE_OWNER_REPORT.md under the20261113
loading_tolerance_go evidence directory. Compact deep-first stacking/outward
progression review retained separately from floor/floor/stack qualification.

## Runtime settled-view continuation -- 2026-11-14T00:43:55+08:00

dfd62e45396bd22537ea37efa33c1e1de0769b40/build32 now binds actual successful empty settled Action receipts to
measured reprepare and persistent original-task aliases without resetting time or
counts.438source/46installed/13actualO-native-controller passes,227install checks.
Native archive cap failure retained; bounded7.780MiB reconstruction without rerun.
Only S2-VIEW-RUNTIME-CONTINUATION closes. Fresh sensor acquisition,normal-cycle
call/dispatch,triggered full-model recovery and G/O lifecycle still required.
See docs/status/evidence/loading_tolerance_go/20261114/VIEW_RUNTIME_CONTINUATION_REPORT.md.
