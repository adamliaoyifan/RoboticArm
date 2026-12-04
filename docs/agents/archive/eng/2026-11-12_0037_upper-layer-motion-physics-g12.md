# 2026-11-12 -- Upper-layer physical execution G12

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: ULD-UPPER-LAYER-20261110
- subtask: MOTION-PHYSICS
- base_revision: 004fae997d1bda9d64f76b4cf70e7c3a9669ca05
- started_at: 2026-11-12T00:36:49+08:00
- completed_at: n/a

## Summary

Request-driven nominal placement milestone passed in ideal aligned-box physics
(case10 source14e6f73a, independent14/14 audit). Current source577fda2d adds
shutdown-tail durability, stricter-config normal selection, profiles and docs.
Formal G12 remains open: calibration54, contact error tubes and five-seed
existence/reliability are not certified by this single case.

## Six-point design discussion clarification

Latest user discussion refined sole research plan section16 (32 added lines):
separate geometric overlap, pressure area and stability hull with provenance;
release experiment scans support area rather than suction-release area and groups
by contact layout; derive straight push direction from box targets, then select
panel patch and contact height. No measured push-force or overturning certificate
is claimed. Added16.9 input/candidate/validation/ranking/physics sequencing and
confirmed ideal-input first, camera later. This turn changed documentation only;
no simulation or new scored run. Existing implementation/evidence remains intact.
Validation: targeted plan diff/check; primary research sources rechecked at
https://proceedings.mlr.press/v87/bauza18a.html and
https://diffusion-policy.cs.columbia.edu/ . Full physical feasibility remains open.

## Lower-box side-jam diagnosis and contract correction

Research commit9cf7c48e adds support_contact.py: point on payload bottom AND
support top AND compatible normals AND bounded depth. Shared by source FCL and
native execution observer. Native normal direction remains signed; FCL uses
unsigned alignment because object order controls orientation. Original bottom
point-only exemption accepted a vertical side contact at the same bottom corner.
Physical_action_g12_10 is terminal failed, capture_complete=true, no sim residual.
Actual relative panel/box angle1.00249deg exceeds1deg; this is not a false gate.
Replay finds first vertical lower contact302.882s versus old stop304.362s,
after14753 observations/35166 prior valid lower contacts. No new physical run,
no measured braking claim. 85 tests pass including source FCL positive support
and negative bottom-corner side collision. Old certificates require regeneration.
At common30mm advance,09/10 lateral errors4.376mm/-0.0116mm; each one run only,
no reliability or contact-force causality claim. Still no complete physical success.

- docs/status/evidence/uld_upper_layer_v1/support_contact_contract_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/material_axis_g12_01/comparison.json
- docs/status/evidence/uld_upper_layer_v1/physical_action_g12_10/push_patch_rejected_audit.json

## Support-driven search and physical11 pending

Seam geometry audit finds all400 old samples cross a transverse seam; failed
action first enters at143.333mm, matching native side-contact onset. This is
sampled geometry, not proof every possible action is infeasible. Connected05
correctly rejects old candidate snapshot after material fixture identity changes;
06 regenerates with same observation and finds same nominal layout, no physical
rerun of it. Commit4dd84d19 orders lateral positions by measured union contact
ratio/COM margin before center distance, retaining every sampled position.
No known success pose or scene-ID special case. Connected07 same inputs/config/
model hashes and disabled-pair sets: first y=-.214m, area.6181818, first action
full12-stage plan in86.441s, nominal duration301.257s. Geometry may still jam.

Commit00cf6e14 adds continuous support_ready gating during push. Old10 archived
support first drops below.6 at303.242s, minimum.18412/COM-.16740m; side-contact
gate already catches that case earlier, no double-counted benefit. 88 tests pass,
including absent native contact, area and COM negative cases. Physical11 now
executes07 through actual controller under stricter monitor; no outcome yet.

- docs/status/evidence/uld_upper_layer_v1/candidate_support_order_g12_01/experiment.json
- docs/status/evidence/uld_upper_layer_v1/connected_paths_g12_07/summary.json
- docs/status/evidence/uld_upper_layer_v1/physical_action_g12_11/manifest.json

## Physical11 terminal nominal success

Physical11 completed actual12-stage controller/contact chain under execution
source00cf6e14, fixture05 explicit material-X friction basis/mu.8. No object pose
commands or geometry/mass changes. Passed former seam and final retreat/stable3s.
Independent archived-input audit:15510 observations/2664 push, all12 audited gates
pass. Final error.085263mm/.000174deg; maximum observed lower motion.192312mm/
.021976deg. Max push transverse error.06576mm/rotation.01245deg, min support
ratio.618259/COM65.043mm; native lower contact in every push monitor sample.
Detached pose-command count0, command/constraint components absent. Capture
complete115237174B, owned process group teardown and no residuals verified.
Exact final hull containment and151 observations over3s stable also audited.

Sole plan19.16 records scope. This is one unscored ideal-input nominal success,
not formal C5, reliability, camera/hardware or full G12 acceptance. Remaining:
complete-path score/selection, conservative payload tube, release54/refinement,
formal five-seed and remaining A/D. Goal and thread remain open.

- docs/status/evidence/uld_upper_layer_v1/nominal_physics_success_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/physical_action_g12_11/summary.json

## Requirement

Single plan section19/G12 and inherited G9 A-D, generation2. Physical execution
600sim/1800wall; planning600wall; all support/collision/stability criteria remain.
No camera-production claim. Source/config/models freeze before scoring; preserve
failed stage inputs and physical trigger windows. Minimum one actual success
among five seeds is existence only. No relaxation to force success.

## Changed

- Pending execution observer, phase/contact gates and controller integration.

## Verification

- Base51 tests pass: source /opt/ros/humble/setup.bash; /tmp/uld-upper-python/bin/python -m unittest discover -s research/uld_upper_layer/tests -q.
- Controller wiring03: pass, zero detached pose commands, two processed detaches,
  native FK error~3e-15m. No actual attachment/push yet.
- Full physical/C and release54: not run; implementation pending.

## Result

Open; no integration pass and no physical feasibility claim.

## Pointers

- docs/agents/discuss/2026-11-12_0036_uld-upper-layer-motion-physics-g12.md
- /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md
- docs/status/evidence/uld_upper_layer_v1/connected_paths_g11_15/action_0073/result.json
- docs/status/evidence/uld_upper_layer_v1/controller_rehearsal_g11_03/summary.json

## Contact geometry implementation

Source p04 face lies behind seal TCP. Candidates now bind immutable source-derived
plate frame/rounded polygon identity; push phases use explicit push_plate mode.
Only designated p04 patch is exempt, never every panel body. Reuse validates
source assets/models/schema. Old309s result is nominal only; contact_review.json
records the supplemental finding without changing original artifact. Physical
execution remains not_evaluated. See docs/status/evidence/uld_upper_layer_v1/contact_geometry_g12_01.

## Native observation and nominal executor

Intermediate commits6faac4a4 and8ddb7869 implement separate source plate/seal frames,
immutable measured observations, 3D-clipped near-contact support, phase monitor,
and real-controller nominal probe. 65 contracts pass. Connected_paths_g12_01
600s search found2 complete nominal plans; no physical claim. Monitor rehearsal01
stopped on a24ms poll gap; original native raw stream had every1ms state. Offline
100-sample replay measured mean6.04ms total /4.50ms FCL. Bounded native-history
draining preserves100Hz samples and rejects actual gaps/backlog>100ms. Rehearsal02
actual hold passed206 samples, max10ms spacing /27ms backlog; teardown complete.
Full nominal physical probe next, then remaining robust/calibration/C/D gates.

- docs/status/evidence/uld_upper_layer_v1/connected_paths_g12_01/summary.json
- docs/status/evidence/uld_upper_layer_v1/monitor_rehearsal_g12_01/summary.json
- docs/status/evidence/uld_upper_layer_v1/monitor_profile_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/monitor_rehearsal_g12_02/summary.json

## Native empty-contact observation fix

Physical_action_g12_01 reached pick_lift but stopped because legacy contact topic
stopped publishing after platform separation. All native1ms states preserved,
contact last56.859s; no completion claim. PostUpdate now exports actual per-step
ContactSensorData, including empty component cleared by source Physics, rather
than inferring absence. Source Physics also retains WorldPoseCmd one iteration;
explicit detach removes previous command before physics. Counter and component
presence are monitored after detach. Native build07 and66 contracts pass; new
fixture vacuum_g12_02 hashes binary. Actual contact transition next, unscored.

- docs/status/evidence/uld_upper_layer_v1/physical_action_g12_01/summary.json
- docs/status/evidence/uld_upper_layer_v1/native_contact_component_g12_01/manifest.json

## Attachment integrity mechanism replacement

Physical_action_g12_02 observed current empty contacts and reached inversion, then
stopped at payload/ULD4.777mm. Native pose audit measured48.7mm/5s and97.5mm/10s
attachment drift in the retired WorldPoseCmd follower. Direct observation, not a
trajectory infeasibility result. Replacement uses native DetachableJoint at the
measured actual relation, no payload pose/velocity/force commands at any phase.
68 contracts/build08 pass; new fixture vacuum_g12_03. Actual attachment relation
and detached joint absence now monitored. Physical verification pending.

- docs/status/evidence/uld_upper_layer_v1/attachment_integrity_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/native_fixed_joint_g12_01/manifest.json

## Native fixed attachment and clock boundary

Native_fixed relation audit over69,775 attached1ms samples measured max1.497um
translation error, replacing retired follower max222mm. Physical_action_g12_03
passed inversion and entered insertion, then clock age>100ms stopped it. Last
clock124.736s, last valid native124.830s; native backlog<=43ms, lower pose age<=35ms.
Root clock delay mechanism is not established. Supplemental capture_audit marks
that dump incomplete: exact rejected reader input/independent clock trace missing.
Added own clock-only ROS executor/raw trace and reader rejection payload capture.
Actual ROS test with main node never spun passes;69 total contracts pass. No
relaxed freshness/monitoring threshold. New non-scored whole action probe next.

- docs/status/evidence/uld_upper_layer_v1/attachment_integrity_g12_02/result.json
- docs/status/evidence/uld_upper_layer_v1/physical_action_g12_03/capture_audit.json
- docs/status/evidence/uld_upper_layer_v1/clock_observer_g12_01/manifest.json

## Measured native processing backlog profile

04 exact rejected input resolves this occurrence: selected native92.588s, latest
native92.695s, ROS clock92.696s. It is107ms processing backlog, not a missing clock.
Offline rotation replay61 actual FCL calls: mean11.026ms/max12.356ms; total max
13.851ms. Explicit external50Hz profile uses20ms period, unchanged20ms max gap
and100ms age. No checks removed.73 contracts pass, including actual YAML-loaded
period changing sample count100->50 while preserving native order. Added per-body
actual lower maxima and processing metrics. Release calibration54 source-derived
initial geometries implemented/tested; no54 physical release claim.

- docs/status/evidence/uld_upper_layer_v1/monitor_profile_g12_02/result.json
- docs/status/evidence/uld_upper_layer_v1/monitor_50hz_profile_g12_01/prior_failure_audit.json

## Contact establishment after measured microgap

Physical_action_g12_05 reached complete inversion/insert/lower with50Hz policy,
max backlog22ms. Native support contact never appeared; no detach/push evaluated.
Supplemental support_gap_audit.json measured actual bottom1.726001812m vs two
upper lower-box tops1.725999000/1.725999920m (gap2.81/1.89um), not contact.
d37ec860 adds explicit support_contact_tool_pose separate from nominal settled
handoff box; runtime support_contact_stroke_m default50um bounded by modeled
0.5mm penetration. Reverse constrained IK and whole controller sweep replan,
strict old action rejection, no native-contact gate relaxation.74 tests pass.
Executor exceptions now enter phase/stamp failure ledger. connected_paths_g12_02
regenerates source-certified trajectories from unchanged preserved ideal input.
All are non-scored diagnostics. Physical success/calibration/tube/C gates open.

Contact_establishment_g12_01 archives74 tests/source and runtime YAML behaviour
(0/50/200um separate loads -> changed control endpoints, same nominal box).
Connected_paths_g12_02600wall produced2 full12-stage nominal plans (first
cc06babff2738023fdb6), no physical claim. Actual physical_action_g12_06 launched
with50Hz profile after zero residual sim/bridges check. Scored units remain0.

## Native detach removed-view crash and isolated behavioural repair

06 reached native lower contact129.484s, ratio.61200089/COM64.999mm, then passed
0.1s pre-release dwell. Gazebo crashed on detach in EachRemoved<DetachableJoint>
EntityComponentData (out_of_range); terminal129.756s remainsattached, command
processed count1. capture_audit marks incomplete postwindow; no release/push claim.
Official source DetachableJoint uses RequestRemoveEntity alone. c281de2b retires
premature RemoveComponent, keeps joint ID/attached until component gone nextstep.
attachment_lifecycle_g12_01 passes3 actual native create/detach cycles, each
constrainttrue->false, native advance>=0.1s, zero boxpose commands; final real
controller hold max4.22e-13rad.74 contracts pass. New fixture vacuum_g12_04 binds
build09hash. Same certified nominal joint paths unchanged; physical_action_g12_07
restarts unscored after cleanroom. No calibration/tube/scored C success yet.

## Actual release stability; push contact microgap

07 actually detached129.429s, no constraint/pose commands, withdrew and passed
3s stable tool-separated gate. Actual max translation19.19um/rotation.005322deg
through push_contact, below2mm/.5deg. Did NOT push: native p04 contact absent;
Timeout at276.489s, complete trigger saved. push_contact_gap_audit measured
source plate to actual rear face1.06..3.42um, nominal TCP trackingX-0.412um.
9147ff11 adds runtime push_contact_stroke_m50um bounded by same modeled.5mm,
separate nominal/control start/end with unchanged nominal final box target,
explicit cache keys and full replanning.75 tests pass. connected_paths_g12_03
uses diagnostic target1 (formal/default remains3/min1),600s/15s profile, genuine
source-certified planning; no physical contact assumed. Calibration/tube/score/C
remain open. Physical feasibility of actual push not established.

## Actual push began; intended-normal mismatch and capture reserve

08 established native p04 contact266.776s, push266.956s; actual forward travel
16.16mm, then stopped271.156s on source p04/payload collision(depth0.216um).
Exact rejected input replay: panel/box normal0.033953deg exceeds implicit source
0.025623deg, although declared native/push policy permits1deg. 466c5c13 unifies
UpperConfig intended push/support normal1deg (sealstrict retained); patch,
pointplane1mm, depth.5mm and all otherpairs5mm unchanged. Corrected replay of
same actualq/box/alllowerposes passes; bounded-angle/outsidepatch negative tests
pass;78 total tests. Raw native+legacycontacts duplicated data and plaintext
trigger58MB put08at207708204bytes, budgetfail; no fullpushclaim.
Native fixtures now archive contacts once in native state, failure windowsgzip
lossless; external reserve20MB inside unchanged200MB hardcasebudget, shared
allfilecheck every.5wall sec; originalfailuremetrics preserved if hardlimitfails.
Contact_contract_g12_01 archives78tests/replay pointers. monitor_rehearsal_g12_03
checks live native-only input/capture before fresh fullplanning/physicalrun.

## Measured capture volume and exact decision-input replay

Actual08native270..271s:1000messages,17.19MBplain/3.03MBgzip per simsecond.
Projecting45remainingseconds gives256MB even without duplicatecontacts, so no
fullactionrerun spent on unmeasured budget assumption.17d3825d adds independent
BoundedTrace: callback/history still1kHz; baseline50Hz, fullrate bounded raw
pre2s/post1s trigger with lagreserve, exact input_observation in every accepted
monitor record. Rejectinput preserved in failure path. Nativewindow coverage
required for capture_complete; fullposes/clock remain.79 tests pass.
Capture_rehearsal_g12_01 deliberate DIAGNOSTIC_CAPTURE_REHEARSAL afterhold:
9224native seen/462baseline;3001rawtrigger over3s/max1ms;103actualdecision inputs
reader-replayed identical; total2.47MB, capturecomplete. No physicalactionclaim.
Connected_paths_g12_04 regenerated full12stage sourcecertificate142s target1.
Physical_action_g12_09 now launches with corrected normalcontract and verified
observability, after zero residualprocesscheck. Scored units0; robust/score/
release54/formalC not complete.

## Measured lateral drift and controlled material-axis experiment

09stopped275.422s PUSH_REFERENCE_ERROR lateral5.00999mm/angle.000600deg, after
33.984mm actualforward. Source toolYrange21.87um,1965lower normals allvertical,
35672panel normals almost+X; not toolpathsideways. Full actualdecisioninputs and
3001native3s/max1ms trigger preserved; capturecomplete/104848829bytes.
DART6.12.1 defaultZ tangent with nearlyverticalactualnormals yields basis angles
median19.67deg/86.16%>5deg; fixedmaterialX basis<4.8e-9deg. Source-established
possible square-friction bias, not measured force/cause proof. Material profile
module defaults baseline null; alternateexplicitX YAML changes only26fdir1
fields (allother parsedSDFidentical). μ/mass/meshes/masks/limits unchanged.
80tests pass; primary material_axis_g12_01/experiment.json records one unscored
controlled same-path comparison, no reliability bar. No forcefeedback introduced.
Newfixture vacuum_g12_05 binds profile; initialstate revalidation stillrequired.
Full nominal physical success, formalC, robusttube, ranking and release54 open.

## Six-point discussion interface supplement -- 2026-11-12 04:46 +08:00

Documentation only: sole research plan16.10 now names logical support prediction,
observation, push proposal and release-trial contracts, owners, lifetime and
private caches. Clarifies straight reference applies only after handoff; actual
box motion remains independently observed. Release-area boundary requires both
stable/unstable observations within each contact-layout group, otherwise report
observed range only. Ideal native contact feedback is not claimed on D555-only
hardware. No code/config changes or new simulation. Existing experiment and
acceptance history preserved. Source research rechecked at Lynch/Mason ICRA92
author page and Bauza/Hogan/Rodriguez CoRL2018 PMLR page.

## Full-path score and selector integration -- 2026-11-12

Research3a8f47fc adds immutable runtime selection policy, conservative nominal
full-path scoring, source/model/snapshot/path binding, collision anchored tiers
and geometric action dedup. Worker preserves nominal path before scoring; only
complete scores enter parent selection. Physical probe selects again, fails
closed on missing/stale proofs, and keeps fresh-state/source guards.98 tests pass.
Path_clearance_g12_03 real12-stage audit151.581s passes lower/upper robot bounds
5.337614/5.585755mm, payload5.113594mm; limiting link3/mid360 mount at inversion.
1um explicit numeric enclosure handles observed29.632nm FCL/bounds discrepancy;
not global numeric calibration. Read-only selection_contract_g12_01 accepts real
score and rejects6 explicit modified/missing/stale/under-policy inputs.
Integrated scored_search_g12_01 currently runs offline under600s, target3/min1,
max400 diagnostic candidate cap, fixed fixture05/old07 observation, no sim.
Integration result pending. Tube,54 release,formalC5/A-D remain open.

- docs/status/evidence/uld_upper_layer_v1/path_clearance_g12_03/score_result.json
- docs/status/evidence/uld_upper_layer_v1/selection_contract_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/scored_search_g12_01/manifest.json

## Tube feasibility profile and score-worker failure contracts

Separate offline payload_tube_profile_g12_01 measures source distances at stage
knots/midpoints.5mm/1deg isotropic box displacement bound11.323mm is too loose
at one push_pre witness: nominal noncontact plate distance12.717mm cannot prove
5mm after subtracting that bound. This is an insufficient bound, not observed
collision. Nine focused plane-preserving lateral/yaw samples all retain support
and noncontact clearance>=9.270mm. Neither finite diagnostic proves full tube
or intended contact safety; stronger anisotropic/contact-conditioned proof
remains required. Other sampled stage minima>=23.949mm. No sim/physics claims.
Three new worker behavior tests pass: rejected score cannot admit nominal path;
score kept separate from failed-search accumulator; scoring crash preserves
nominal input/error and produces no accepted result. Existing98 tests passed
before these3 were added; no broad verification repeated without cause.

- docs/status/evidence/uld_upper_layer_v1/payload_tube_profile_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/payload_tube_profile_g12_01/conditioned_samples.json

## Integrated search passed; physical12 repeat failed at seam

Research10aa0ab5 records current result and3 worker tests. Scored_search01
600.089s retains1 complete scored distinct plan, target3/min1. Second complete
nominal preserved, scoring timeout excluded. Archive config hashes verified.
Physical12 reselects/revalidates this plan and executes actual controller. It
fails push294.513s on next lower-box vertical edge, about143.3mm progress.
Capture complete/replayable122147340B, full native trigger3001 samples spanning
292.513..295.513s. First side contact294.507, last294.561,152 point records,
max depth1.747um. Lower max.580mm/.03224deg remains within policy; forbidden
contact independently rejects. Owned3552824 stopped, no residuals verified.

Read-only scored_physics_audit_g12_01 proves exact controller trajectories and
fixture equal11/12;6 execution/contact/observation/native source files equal.
Actual attachment relation differs1.009um. At140mm, front-bottom edge vs next
box top is +.686/+.711um in11, -8.587/-6.713um in12. This is geometry evidence,
not proof of contact-force, friction or attachment causality.11 success baseline
archive50Hz cannot rule out sub20ms contacts.12 scored path binding passes.
Prior one success remains a nominal observed result; repeat failure prevents
robustness or full integration acceptance claims. No gate relaxed, no blind rerun.
Next prioritize full-rate bounded contact observability and source seam/tube
proof before another full action or formalC. Release fixture design19.18 pending,
54/refinement/C5 and remainingA/D open. Goal/thread remain active/open.

- docs/status/evidence/uld_upper_layer_v1/scored_search_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/physical_action_g12_12/summary.json
- docs/status/evidence/uld_upper_layer_v1/scored_physics_audit_g12_01/audit.json

## Six-point draft consolidation -- 2026-11-12T05:43:51+08:00

User discussion consolidated in sole research plan16.11. Explicitly separates
geometric union/pressure area/static support hull, static support from load
transfer and dynamic tipping, and nominal straight box reference from physical
execution. Retains ideal-input-first, hard gates before ranking, collision-first
selection and existing release experiment/config rules. No new implementation,
simulation, threshold relaxation or lifecycle closure in this discussion turn.
Primary stable-pushing and GP/MPC research rechecked; no company deployment claim.

- /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md
- https://publications.ri.cmu.edu/stable-pushing-mechanics-controllability-and-planning
- https://proceedings.mlr.press/v87/bauza18a.html

## Native coverage and source seam localization -- 2026-11-12T05:50:05+08:00

Prior discussion-only turn changed authoritative plan; this continuation adds
source geometry event analysis. Native guard05fc23ef/coverage0db1b0ac preserved;
static hold audit14 checks pass:2092 raw1ms steps/2.092s,104 full20ms samples,
58ms backlog,zero box commands/motion,complete1393326B,owned3560456 stopped.
Offline witness shows all tracking/support/lower limits pass while native side
contact fails. New push_seam_events uses continuous translating-polygon SAT,
records source entry/exit/gaps in nominal score, execution source dependency
checked. No contact rule relaxed. Archived actual failure at143.336237mm lies
2.907um past source entry143.333330mm.114 tests pass after preserving two
ROS-PYTHONPATH startup failures;6 new source-geometry behavioral cases.
README and sole plan19.21 updated. No new sim/action/formalC; goal stays open.

- docs/status/evidence/uld_upper_layer_v1/native_contact_hold_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/strict_contact_witness_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/push_seam_events_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/push_seam_events_g12_01/tests03.log

Implementation/documentation committed in research5dcaa8ec. Evidence manifest
records exact revision,114-test command/log and preserved environment failures.
Historical cleanup deletions remain unstaged; no primary code changed.

## Noncontact envelope and source route repair -- 2026-11-12T06:12:31+08:00

Implemented directional SO3/translation box envelope and continuous source
motion bounds, no contact waiver. Original push_pre has unproved4.087468mm
noncontact lower bound; source OMPL envelope scene finds a26-node route in
12.072s from identical endpoints. Requested seed0 rejected by OMPL→actual1,
manifest explicit, no formal seed consumed. Source independent tube validation
passes581 checks/303 intervals at5.006494mm. Complete repaired plan re-score
110.206s passes: robot5.337614..5.585755mm,payload5.113594mm; selector accepts1.
Other11 stages unchanged; nominal duration303.005s. Final independent audit
15 checks passes all6 released-box noncontact envelopes and source/config/plan
binding.130 tests pass. New source scene refuses moving/attached world box,
missing undeclared pairs/stale identity/deadline all fail closed.

This is geometry/path progress, no new physical action. Contact uncertainty
explicitly not_evaluated/execution_admitted=false; source seam side contacts
remain forbidden. Automatic joint-search integration, contact tube, release54/
refinement,C5,A-D remain open. Sole plan19.22/README updated; no goal closure.

- docs/status/evidence/uld_upper_layer_v1/envelope_route_g12_01/planning_result.json
- docs/status/evidence/uld_upper_layer_v1/envelope_repaired_score_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/envelope_repaired_audit_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/envelope_repaired_audit_g12_01/tests130.log

Research9bdf2a2d commits this implementation and sole plan19.22. All3 new
implementation modules match final audit archive SHA256 exactly.130 tests and
15 audit checks are durable; goal and lifecycle remain active/open.

## Integrated envelope search and strict-contact counterexamples -- 2026-11-12T06:32:43+08:00

Researchcbe08e9c integrates noncontact preparation/independent repair before
scoring and requires bound complete certificates in selection/execution policy
checks.136 broad tests plus4 final worker boundary tests pass. Real public
entry600.097s/3 actions retains1 scored+noncontact nominal plan; automatic
push_pre repair lower5.031869mm. Six released-box noncontact stages pass;
robot score lower5.337614mm,130.152s full score. Action2 envelope route fails
and is preserved/excluded; action3 deadline watchdog terminates and preserves
input/last state. Frozen-source rejudge12 checks passes. No simulation launched.

Independent fixed-source contact witness: advance25um past source seam, box
Z-50um,zero rotation/lower movement,area.871561/COM200mm,all depths<=49.985um
within original bounds; side contact depth24.9999um remains forbidden. Same
explicit probe finds witnesses for400/400 archived candidates. Finite-set
geometry counterexamples, not global infeasibility/physical failures. First
witness serialization failed on NumPy bool; original script/error preserved,
serialization corrected before rerun, geometry unchanged. Sole plan19.24 records
scopes; no contact waiver, no full action/formalC, goal/thread remain open.

Next contact-model changes require explicit higher-generation contract and
positive/negative geometry/dynamics checks. Release54/refinement/contact tube/
C5/A-D still open; existing nominal success remains limited, not robust proof.

- docs/status/evidence/uld_upper_layer_v1/envelope_joint_search_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/source_seam_tube_witness_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/source_seam_tube_matrix_g12_01/result.json

## Material-edge diagnostic -- 2026-11-12T06:43:18+08:00

Offline diagnostic only: unchanged strict contact rejection, no execution
admission. Source400 candidates/520 rejected points and native52 frames/152
points all fit material-edge/normal-cone geometry; max native edge distance
42.894804um. Native first failure remains294.507s. Actual first-to-last
contact54ms advances box/tool0.070154/0.050010mm; after monitor rejection
tool does not advance5mm. These observations cannot establish safe traversal
or jam causality.143 tests pass; no Gazebo/new physical/scored unit. Sole
plan19.25 records scope. Contact tube/release54/C5/A-D remain open.

- docs/status/evidence/uld_upper_layer_v1/edge_contact_source_diagnostic_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/edge_contact_native_diagnostic_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/edge_transition_motion_audit_g12_01/result.json

Research commit `a287c6d2` contains diagnostic,7 tests,README and sole plan19.25. Three evidence manifests match committed diagnostic source; artifact hashes verified. Lifecycle remains open.

## Release fixture model and execution entrypoint repair -- 2026-11-12T06:50:42+08:00

Observed committed physical_probe IndentationError during entrypoint check;
original code/compile error preserved, indentation fixed with policy/model
checks retained.144 tests incl7 CLI help-load subtests pass after fix.

New release_fixture keeps8 original mesh/primitive collisions and material
transforms, welds source1.222kg/COM/inertia; independent source kinetic-energy
check passes. X/Z force-controlled prismatic carriage axes remain container
aligned at tool yaw0/90. External YAML controls declared carriage hardware
parameters, not source-tool dimensions. Native attachment/capture/world/live
calibration are not implemented by this module.

First149 tests found9-digit numeric serialization errors~3.21e-9; failure
source/log durable,17-digit roundtrip fixed without relaxed gate. First schema
audit rejected collision/visual duplicate names; all21 failing models/logs
preserved. Fix uses unique visual names. Separate immutable02 attempt has
54 cases:21 actual ign sdf -k passes,33 geometry-unavailable retained;6 checks
pass. Final150 tests pass, source+artifact hashes verified. No Gazebo/physics/
formalC or release samples. Sole plan19.26 records next native attachment and
startup/capture/withdraw rehearsal requirements. Goal and lifecycle stay open.

- docs/status/evidence/uld_upper_layer_v1/release_fixture_build_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/release_fixture_build_g12_02/result.json
- docs/status/evidence/uld_upper_layer_v1/release_fixture_build_g12_02/tests150.log

Research commit `f861d858` contains this preparation and sole plan19.26. Successful02 archive is772745 bytes/109 inventoried files; failed01 retained925166 bytes/113 files. No full-action or release-stability admission.

## Native release wiring and next attached hold -- 2026-11-12T06:57:01+08:00

Research1b75558c freezes sole plan19.27/native joint-list and same-step lower
observation wiring, world builder and non-scored attached-hold entrypoint.
152 offline tests pass before final publisher/capture boundary refinements.
First native compile rejected const GetElement; source/error preserved, const
FindElement fix builds independently. Original arm library is not overwritten.
Fixture05 ratio.60/yaw0/repetition0 source-bound world validates via ign sdf -k.
Next single owned Gazebo run is3s attached hold only; no commanded movement/
release or scored samples. Gate/command/capture scope in sole plan19.27.

- docs/status/evidence/uld_upper_layer_v1/release_native_wiring_g12_01/tests152.log
- docs/status/evidence/uld_upper_layer_v1/release_native_wiring_g12_01/release_scene.json

## Native attached hold complete -- 2026-11-12T07:01:58+08:00

1b75558c native release carriage attached-hold actual Gazebo rehearsal passes
14 runtime checks, no joint movement/detach request. Complete6832 native
1ms frames0.001..6.832s,24 same-step lower poses,6631 support frames/26524
strictly valid support points. Frozen-source independent audit12 checks passes.
Lower initialization settles4.2532mm; this is above3mm if measured from first
frame and is NOT execution-gate success. Tool/payload drop3.991213mm together.
Separate settled baseline at3s gives3.832s/3833 frames with no recorded lower/
box motion and every-step support,6 checks passes; attached initialization only.
PGID3594276 stopped, no live sim left. Source/binary/complete capture durable,
no physical release/scoredC. Sole plan19.28 records exact scopes/next stage.

- docs/status/evidence/uld_upper_layer_v1/release_attached_hold_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/release_attached_hold_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/release_attached_hold_g12_01/settled_tail_audit.json
- docs/status/evidence/uld_upper_layer_v1/release_native_wiring_g12_01/manifest.json

Research `63a48972` records sole plan19.28 after implementation `1b75558c`. Attached-hold archive2241677 bytes/86 files; wiring3131416 bytes/16 files. All artifact hashes rechecked. Goal/lifecycle remain open; no release/full-action completion claim.

## Carriage observation and calibration initialization -- 2026-11-12T07:16:12+08:00

New carriage normalization uses same-step24 lower poses and shared signed
contact decoder; box geometric-centre/tool TCP poses are container absolute,
XZ joints metres, not arm angles. Stateless input rejects identity/geometry/
commands/missing data; ReadyWindow owns per-case immutable stable baseline.

Real6832-frame/342 full-decision replay01 correctly finds no strict readiness:
max area.5999999939906693 <.60. Full342 area-policy failures preserved; no
clamp, threshold reduction, fixture movement or invented support.

Independent CalibrationReadyWindow follows existing19.18 below-policy workload
authorization: keeps failed policy/accepted=false/ready=false/admitted=false,
separate calibration_ready requires unchanged physical contact/attachment/lower/
stability checks. Replay02 first calibration initialization3.221s, ratio
.599999993934204,COM54.999997mm. Strict readiness remains absent. No Gazebo.
Measured-start downward/outward quintic carriage references use runtime
.06/.15m distances and2mm/s bounds,56.25/140.625s. These remain uncertified,
unsent, non-admitting; native detach/collision/actual tracking still required.
160 tests and frozen-source17-check audit pass; exact input/config/frame/
source hashes, full normalized decisions/references are durable. Sole plan
19.29 documents interfaces, ownership/lifetime, limits and next runtime work.
Release54/contact tube/C5/A-D and goal/lifecycle remain open.

- docs/status/evidence/uld_upper_layer_v1/release_observation_replay_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/release_observation_replay_g12_02/result.json
- docs/status/evidence/uld_upper_layer_v1/release_observation_replay_g12_02/audit.json
- docs/status/evidence/uld_upper_layer_v1/release_observation_replay_g12_02/tests160.log

Research commit `55a31b68` contains these interfaces,160-test implementation and sole plan19.29. Replay01 retained506541 bytes/69 files;02 is2209989 bytes/83 files. Both artifact inventories reverified. No physical release or full-action completion claim.

## Full tool contacts and joint publication wiring -- 2026-11-12T07:25:00+08:00

Research60452563 freezes sole plan19.30/full8 tool contact-component telemetry
and persistent joint Double publication; no force/dynamics/payload command
change.165 final tests pass;3 protocol tests with ResourceWarning raised show
clean close after initial warning identified stdout leak. Native build02
succeeds; real transport-only3 target pairs,rail rejection,3 malformed native
protocol inputs pass4 checks. This is no actuator/physics tracking proof.
Next owned fixture05 ratio.60/yaw0/repeat0 hold with world02/new independent
plugin checks16 gates incl complete8 components/no tool contacts each step.
No move/release requests or scored units.

- docs/status/evidence/uld_upper_layer_v1/carriage_command_transport_g12_01/result.json

## Full-tool native hold and transport results -- 2026-11-12T07:30:04+08:00

60452563 full-tool contact hold actual run16 checks passes. Complete6764
continuous1ms frames0.001..6.764s,all8 tool components available each step,
no observed tool contacts,no move/detach request. Independent frozen-source
normalization14 checks passes,26252 strict native support points. Real-frame
missing camera/unavailable component rejects. Input identity2 checks passes.
Owned PGID3603446 stopped,complete replayable capture durable,no sim remains.
Tool-positive contacts and controller PID tracking not exercised.

Native transport3 target pairs/3 malformed inputs/rail rejection4 checks pass;
archived source matches60452563.165 final tests plus3 clean protocol tests
pass. Sole plan19.31 records observations and limitations. No physical release
or scoredC; independent collision certificate,tracking/stop,detach/withdraw/
stability and54/contact tube/C5/A-D still pending. Goal/lifecycle remain open.

- docs/status/evidence/uld_upper_layer_v1/release_tool_contacts_hold_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/release_tool_contacts_hold_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/release_tool_contacts_hold_g12_01/input_identity_audit.json
- docs/status/evidence/uld_upper_layer_v1/carriage_command_transport_g12_01/result.json
- docs/status/evidence/uld_upper_layer_v1/tool_contacts_wiring_g12_01/manifest.json

Research `5a6da973` records sole plan19.31 after implementation `60452563`. Wiring3594670 bytes/18 files; full-tool hold2747837 bytes/92 files; transport551038 bytes/16 files. All artifact inventories reverified. Goal and lifecycle stay open.

## Reply -- eng/codex -- 2026-11-12 07:47 -- codex/gpt-6

Research32e2672e adds continuous nominal release-carriage withdrawal certification and plan19.32 (also commits prior discussion-only16.12). Real captured3.221s calibration-ready input replays against all8 source tool parts,28 world colliders and ground:6 midpoint checks/4 intervals/1389 pair queries, noncontact lower9.998996mm, strict separating-interface lower2.998991mm. All source meshes and actual observed24 lower poses retained; sourcep04 seal interface uses positive whole-part box-bottom halfspace separation only during down, outward/all other pairs keep5mm. No side-contact waiver or execution admission.

Verified carriage axes and joint chain, exact source part identities, .9g source dimension round-trip below existing1um enclosure, sample-to-measured-start binding and monotone two-stage path; reject omitted camera, altered axis/lower size, unobserved dynamic obstacle, forged intermediate waypoint, empty/missing stage, nonrigid observation and deadline. A synthetic thin interior obstacle passes both endpoints and fails outward interior. Initial .9g rejection and an initial test obstacle hitting down rather than asserted outward stage are preserved.173 full behavioural tests pass. No new Gazebo or physical release in this turn.

Evidence `docs/status/evidence/uld_upper_layer_v1/release_collision_g12_01/`:138 files/2747299 bytes, source/config/input/world/model archives and all hashes verified. It remains a frozen-geometry nominal certificate, not an error tube, full-arm reachability, controller tracking, detach/withdrawal or post-release stability proof. Next required work is actual monitored controller motion/stop and native detach followed by down/out and independent3s stability.54/refinement, contact tube, C5 and A-D remain open; goal/lifecycle unchanged.

## Reply -- eng/codex -- independent controller/clock/phase rehearsal -- 2026-11-12T08:11:58.626423+08:00

Research3a8a5cd9 implements independent actual release runner, strict native-step monitoring, full observed geometry50Hz, separate clock, ordered capture, measured q hold and configured tracking limits. Offline2000-step replay requires3.739736s for1.999sim seconds; explicit0.25 pacing profile keeps1ms physics and all geometry/materials.187 behavioural tests passed before live rehearsal.

trial01:8143 native frames/8142 clock, raw producer pause103.963852ms at7.143→7.144 coincides with mistaken100ms WALL freshness guard. Existing age policy is SIM domain. Source mechanism corrected in d9742383: retain100ms sim backlog, use existing10s wall condition budget for a stopped stream and preserve failure ages/stamps/queue.188 tests including pause/backlog/empty-queue behaviour passed. Callback exact stream age was not captured in01 and is not claimed established. Audit11 checks/4452 strict supportpoints; native detach occurs7.145 after failure; no withdrawal/stability success.

trial02:8154 native/clock frames,19ms max sim processing backlog; native/service detach confirmed7.154s. Motion-stage logger then raised duplicate name TypeError before any withdrawal command. Audit9 checks/4468 strict supportpoints, no tool contacts/box or lower drift. Archived old function reproduces error offline;73952083 uses explicit record_event(trace,event_type,**payload),189 tests pass. Both runs captured full bounded units/postwindow then owned teardown, no residual Gazebo. Neither is a release sample, full-arm result,54/C success or reliability claim.

Primary evidence:release_execution_wiring_g12_01;release_controlled_trial_g12_01(135files/47894106bytes verified);release_clock_domain_g12_01;release_controlled_trial_g12_02(136files/48188053bytes verified);release_trial_events_g12_01, under docs/status/evidence/uld_upper_layer_v1. Sole plan19.33–19.35 records exact profiles, frozen entries and failures. Next trial03 retains scene03/thresholds and must physically down/out plus3s independent stability. Goal/lifecycle remain open.

## Reply -- eng/codex -- independent physical release verified -- 2026-11-12T08:40:09.400631+08:00

Frozen73952083 trial03 passes actual native detach→controller down→outward→independent3s stability. Owned PGID3618782 stopped, no remaining simulator. Native/clock207029 frames each, native0.001..207.029s continuous1ms; processing backlog15ms. Native detach7.152s; down7.152..63.402; out63.402..204.027; independent stability204.027..207.027.830.312wall seconds. No payload commands, forbidden tool/side contacts or residual attachment.

Frozen-input/source replay reads every207029 frames, checks199992 baseline-native steps/799968 strict signed valid supportpoints/10000 full actual-geometry/support states. All12 gates pass. Negative trial02 audit reads all8154 and rejects missing two motions/independent stability and stop event despite valid detached/geometry/contact/pose checks. Initial audit JSON-list/tuple decode rejection is preserved, then initial sample restored through exact archived native reader and compared to stored JSON; physical/product data unchanged.

Max box displacement0.001462756mm/0.000098225deg; lower0.001905381mm/0.000137747deg; tool tracking1.197259mm/0deg. Observed50Hz clearance24.998996mm, nominal continuous lower9.998996mm (distinct scopes). Geometric area0.599998055..0.599999994 and minCOM54.998718mm. Initial execution policy stays FALSE, no threshold rounding/waiver: independent diagnostic calibration only, execution_admitted=false. Pressure/load share unavailable. No full-arm/flip/push/contact-tube/positive toolcontact/D555/reliability/C/54 claim.

Sole plan19.36 recorded in b3f2edb4. Evidence docs/status/evidence/uld_upper_layer_v1/release_controlled_trial_g12_03: 155 files/143573832 bytes, all hashes and source assets independently verified. support_trace.jsonl.gz retains each geometric patch/hull/COM/native-contact hull. trial02 added negative audit and retained prior results; all01/02/03/fix/wiring inventories verified.189 behavioural tests remain the frozen code baseline, no redundant rerun after docs-only commit.

Next: execute54 matrix/geometrically unavailable accounting and any valid1% refinement, complete strict contact envelope/admission and formalC5/remainingA-D. Whole goal and existing MOTION-PHYSICS lifecycle remainOPEN.

## Six-point discussion: responsibility and release-window correction

Documentation-only follow-up in sole worktree plan section16.12: added bounded
input/candidate/validation/ranking/execution/calibration responsibility table;
already-picked execution binds the actual grasp transform, rather than consuming
a newly optimized grasp. Clarified batched joint search and min1/target3 stopping.
Section16.3 now starts the independent3s stability window only after complete
tool withdrawal; the release/withdrawal interval remains monitored throughout.
This reconciles early wording with later physical trial semantics, without
changing historical results or thresholds. Primary pushing research pages
rechecked: Bauza CoRL2018 and Diffusion Policy project. No code, simulation, new
calibration sample or scored result in this discussion turn.
Validation: scoped plan diff reviewed; git diff --cached --check passed before
commit. Existing MOTION-PHYSICS task stays open; full feasibility not claimed.
Pointer: /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md, section16.12.

## Release calibration matrix: first grouped physical evidence

Frozen code55880649, explicit54 catalog7db23089e542ed333c8fc5e2bef7a434637580ebd5220b6932319c4cd44d4872.
New enrolled40%/yaw0 repeats0,1,2 each detached, then stopped for box rotation
0.517400925deg >0.5deg at7.185/7.179/7.181sim seconds. No tool contact at first
failure, constraint gone, no payload commands, valid bottom/top contacts. Full
8185/8179/8182 native frames replayed; all10 audit gates pass; live and replay
metrics identical. Capture/teardown complete; all483 matrix artifacts verified.
Classification: physical_instability3, pending18, geometrically_unavailable33.
No stable bracket, minimum threshold or full-action success claimed. Initial
area/COM remains outside policy; execution_admitted=false. No sim remains.
Pre-sim PYTHONPATH overwrite and offline auditor import typo preserved with logs;
fixed without charging/repeating a physical sample. Goal and task remain open.
Pointers: /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md section19.38;
docs/status/evidence/uld_upper_layer_v1/release_calibration_matrix_g12_01/progress.json
and each cases/<id>/attempt01/instability_audit.json, inventory.json.

## Low-support matrix groups and baseline audit

Continued enrolled matrix in catalog order without runtime/config/model/binary
changes: cumulative12 actual runs,98280 native frames fully replayed.
40%/0deg3 valid unstable;40%/90deg2 valid unstable+1 not_evaluated;45%/0deg
and45%/90deg each3 valid unstable. Casea29c7a731ef198fa41b2 has no support
contact at first instability7.179s; intermittent empty contacts begin7.153s,
last nonempty7.178s, all contact components available and all other9 checks pass.
Do not count as valid, waive gates, infer simulator cause or rerun to fill count.
Diagnosis persisted before continuing other predefined units; case stays
unit_terminal=false and group remains below3 valid samples.
All12 live/replay metrics identical. Independent replay of every controlled-hold
baseline reads36012 frames/12 full3s windows and reproduces all gates. Initial
raw Python tuple/JSON list comparison failure preserved; corrected JSON-equivalent
comparison passes, no physical rerun. All1920 artifacts hash verified,598MB.
Matrix now11 physical_instability+1 not_evaluated+9 pending+33 geometrically
unavailable; no stable bracket/minimum-area/reliability/full-arm or C success.
All owned simulators stopped. Goal and MOTION-PHYSICS task remain open.
Next:50/55/60% nine enrolled cases, calibration refinement where evidence allows,
strict full-contact admission and formalC5/remainingA-D.
Pointers: sole worktree plan section19.39; primary
docs/status/evidence/uld_upper_layer_v1/release_calibration_matrix_g12_01/
checkpoint_12cases.json,baseline_audit_12cases.json,progress.json,inventory.json
and a29c7a731ef198fa41b2_diagnostic_resolution.json.

## Reply -- eng/codex -- progress review and user pause -- 2026-11-12T09:38:26.523965+08:00

User requested progress explanation while the goal is paused. No new experiment
started. Prior 55%/yaw0/repeat0 case1d951f4336353d4bef57 was still running;
recorded attempt01/user_pause.json before stopping only owned PGID3643046.
Runner preserved151176 native frames through151.176sim seconds; capture_complete
and teardown_complete true, owned driver/runner/simulator no longer present.
RELEASE_SIM_EXITED is induced by user-pause teardown, not physical instability.
This interrupted withdrawal is not_evaluated, not a stable calibration sample;
existing progress projection retains it pending and has not been reclassified.

Latest fully assessed matrix:14 physical_instability,1 prior not_evaluated,
6 pending (including interrupted55%),33 geometrically_unavailable. The three
50%/yaw0 repeats each passed10 instability replay gates; no stable minimum
identified. Prior independent approximately60% pilot fully released/withdrew
and held3s, but is excluded from enrolled matrix and not full-arm acceptance.
Full-action nominal success exists with limited prior observation coverage;
strict native seam-contact checks and error-envelope admission remain blocking.
Task remains open; goal paused. No certification or reliability claim.

Pointers: sole worktree plan sections19.16,19.24,19.36–19.39; primary matrix
progress.json and cases/1d951f4336353d4bef57/attempt01/user_pause.json.

## Reply -- eng/codex -- source-bound 60-plus preflight -- 2026-11-12T09:48:35.909515+08:00

User resumed work, selected >=60% and requires full suction panel within unsupported
box region, long side parallel baseY, insertion base−Y. Source TF proves container
+X maps to base[-3.673205e-6,-.999999999993,0]; container yaw0 is correct, yaw90
is transverse. Exact source panel and8tool geometry preflight passes60%/0 only;
65–80% cannot retain200.000007mm required overhang, so skip before physics.
Plan0c987742 section19.40 captures explicit checks, procedure and inherited gates.
Frozen54catalog/runtime/physics unchanged; new primary eligibility_60plus.json and
prepare_60plus.py bind selection and reject changed inputs. Panel containment/gap
behavioural counterexamples pass. Next owned experiment c8884fc049bf7042bbdf is
60%/container0/repeat0; no complete sample is counted before native replay.

## Reply -- eng/codex -- independent63% first trial live -- 2026-11-12T10:04:56.986926+08:00

60% repeat0 live run completed actual down/out and independent3s stable with
207027 native frames; owned simulator stopped. Independent frozen replay ongoing,
not yet classified. Initial measured area.599999993934204 preserves strict policy
rejection, not rounded. Plan0717b4e5 section19.41 freezes supplemental63% group
with3 repetitions and explicit whole-panel8.499993mm gap. Source1%geometry61/62/63
available,64not; original54catalog/runtime untouched. Supplemental catalog and
preflight/plan binding in primary release_calibration_upper_range_g12_01.
First63% trial case723d7c59bf3c0375ed62 running ownedPGID3650998, with only
prior60 frozen offline replay concurrent. Initial63 readiness accepted=True,
measured area=0.6299999939353356,COM=0.07149999666443446m.
No63stable result until full withdrawal/stability/teardown/native replay.

## Reply -- eng/codex -- 60 replay passed and63 repeat1 live -- 2026-11-12T10:18:31.962982+08:00

60 casec8884fc049bf7042bbdf fully replayed207027frames, all12positive checks true;
physical stable calibration only, initial strict policy false, minarea .599997797078139.
Originalmatrix now14instability+1not_evaluated+1stable+5pending+33unavailable;
no3validstablegroup/minimum. Independent16 controlled baselines48016nativeframes pass.
63 repeat0 case723d7c59bf3c0375ed62 completed actual release/down/out/3s,207166
frames, nativecapture and ownedteardown complete. Frozen independent verification
now running; requirements_audit.py additionally checks actual settled/firstdetached
full-panel containment and measured all-lower projection clearance, baseaxes and
observed minimumarea/COM. No source/runtime/collision/support threshold change.
63repeat1 casec9e8f16a120a4f349440 live ownedPGID3654048; prior repeat0 offline
verification only concurrently, no other simulator. Three enrolled repetitions
retain independent starts. Goal/integration remain open.

## Reply -- eng/codex -- first63 fully verified, third trial live -- 2026-11-12T10:33:31.097758+08:00

63repeat0 first_entry independently replayed207166nativeframes/all12stability
checks true; requirements_audit all9checks true. Observed minarea .6299999939353356,
COM .07149999666443446m; actual detached panel/lower projectiongap
.008499997830299644m; observed fulltool minclearance .00849899639411243m.
Initial policy accepted. One enrolled stable sample; group not_evaluated until3.
63repeat1 c9e8f16a120a4f349440 complete207160frames/livevalid,ownedteardowndone,
independentverification now ongoing. Third63 repeat2 dfb682253b53063b2560 live
ownedPGID3657996. Only prior frozen offline verification concurrent. Source/runtime,
physical models and thresholds unchanged. Original16casecheckpoint verified
335538fullreplay+48016baselineframes,2698artifacts/1004100060bytes; interrupted55
originalmanifest had no finalartifactinventory, separatepaused55 snapshot preserves
rawfiles without falsely treating it as valid sample. Initial offline checkpoint
script failure/version retained; no physical rerun.

## Reply -- eng/codex -- longitudinal release group verified -- 2026-11-12T11:01:35.787614+08:00

Research0aefd30e soleplan19.42 records final results, with unchanged frozen runtime
and source assets. 63%/container0 (longbaseY,insertionbase−Y,panelup) 3 independent
starts all physically completed release/down/out/3s and passed12native-replay gates,
9actual-panel/axis/support checks and full3s controlled baselines. Native replay
621488, baselines9003; all3 initial policies accepted.
Min observed area0.6299980951621643,COM0.07149874730378425m,
actual full-panel/lower projected gap0.008499996218785721m,observed fulltool
clearance0.00849899639411243m. Max boxtranslation
1.4154387371367755e-06m/rotation9.48054547507948e-05deg; lower
1.9085421966061425e-06m/0.0001378951689944312deg.
Three actual source panel normals pointup; owned simulation wallintervals disjoint.
512artifacts/412603568bytes hashverified. All owned simulators stopped; no residual
Gazebo/bridge observed. No physical startup retry or threshold/model change.

Currentturn also60% repeat0 valid stable diagnostic, strict initial support policy
rejects actual .599999993934204; no rounding. Source61/62 geometryonly,64+current
flat handoff full-panel geometry rejected; original54catalog untouched. 63group
not minimum/reliability/fullarm/realperception/C proof. In particular8.5mm nominal
gap cannot preserve5mmclearance after5mm edge-normal position error (10mm necessary);
keep original error domain and collision-priority rejection. Do not hardcode63
into planner. Next joint search derives support/tool window with full collision
and original contact-tube admission; seam contacts/formalC5/remainingA-D stillopen.

MOTION-PHYSICS and overall goal remain open. This focused validation is complete.
Pointers: soleworktree plan19.40–19.42; primary release_calibration_upper_range_g12_01/
group_result.json,baseline_audit_3cases.json,preflight.json,geometry_refinement_replay.json,
individual requirements audits,inventory.json; originalmatrix checkpoint_16cases.json.


## Reply -- eng/codex -- SDK support-observation feasibility -- 2026-11-12T11:08:28+08:00

Discussion only; no runtime, release threshold, plan, or simulator change. Source:
`docs/research/huayan_sdk_readable_data.md` (FT section). SDK current is A;
GetInverseDynamics is computed torque, not actual torque. Calibrated wrist FT
can add load-transfer evidence only if a physical sensor is installed, readings
are valid, the full tool/box load path crosses it, and frame/sign, gravity/tool
compensation, baseline, timestamp and noise semantics are established. Hardware
installation/validity remains a user question. Under quasi-static equilibrium,
no unintended contacts, and compensated robot-on-box vertical load L, lower
reaction R = W-L. Area ratio and load fraction are independent quantities.
A rigid held pose may retain load even after geometric contact; low wrist load
can also result from wall support/jamming or grip loss. Therefore combine
geometric support/COM and full-arm clearance with load-transfer observation;
post-release camera stability remains a separate check. Currents/model residuals
are uncalibrated auxiliary signals, not a release gate or measured support ratio.
Previously frozen 63pct fixture observations do not measure pressure area or
load share; those remain not_evaluated. No claim of new validation.

Proposed ownership: SDK acquisition publishes timestamped wrench/state; a focused
load-transfer estimator publishes validity/reasons, compensated vertical load,
free-hanging reference, supported-fraction estimate and uncertainty; execution
consumes this together with planner geometry and camera stability. Thresholds
require measured noise/load-transfer validation, remain runtime-configurable,
and are not assigned an arbitrary percentage in this discussion.
Primary technical references: UR force/torque driver documentation (vendor-specific
compensation semantics cannot be transferred to Huayan); Shan/Pham RA-L paper
https://arxiv.org/abs/2301.13413 for trained internal-signal wrench estimation.


## Reply -- eng/codex -- FT hardware status -- 2026-11-12T11:08:44+08:00

User confirms physical six-axis sensor installation and valid readback are not yet confirmed. Treat FT capability as unavailable/unverified for release decisions until checked; retain current geometry/native-contact/pose validation scope.


## Reply -- eng/codex -- next gate is full-arm trajectory feasibility -- 2026-11-12T11:18:09+08:00

User directs next focus to finding a collision-free executable trajectory to the designated upper placement. Treat current post-pick joint state plus attached box/tool geometry as the start; box-center handoff pose and bound grasp transform define tool targets, not an independently chosen TCP. Enumerate feasible handoff/IK/path candidates jointly rather than fixing the 63pct fixture pose. Check full robot, all tool/sensor parts, carried box, ceiling/container and occupied lower cargo; only explicit phase-specific intended support/push contacts are allowed. Whole-path swept/continuous or conservatively bounded interpolation checks, joint/time constraints and configured uncertainty/clearance are required. No-IK, path-search exhaustion and collision rejection must remain distinct. First motion gate ends at pre-release supported handoff; release/tool-withdrawal/push/final-withdrawal remain separate mandatory gates for whole-task feasibility. Existing fixture stability does not certify a whole-arm path. This turn records focus only; no planner run, implementation, simulator or measured success is claimed.


## Reply -- eng/codex -- orientation reachability exploration -- 2026-11-12T15:22:22+08:00

用户要求先比较朝下/左/上/右、90/270度翻转、可达范围与奇异性。
位置参考均为elfin_base_link中的suction_contact_frame原点；角度为绕base Y的
整体翻转角，不是某单关节旋转量。每方向比较自身法向0/180度自转；
箱长边轴仍平行base Y。10cm网格X[-1,1]、Y[-2.2,-.2]、Z[0,1.5]，
每方向7056位置：下/左/上/右有源验证逆解2939/3497/4537/3497点；
其中腕角裕量>=10deg且1m特征长度Jacobian条件数<=100的诊断点为
2937/3443/4532/3446。该阈值仅用于统一比较，不新增执行门槛。
154502个保留分支全量独立回放；解析IK只产种子，精确源修正后要求
<=.5um/.5urad，未返回解或被拒种子不构成全局不可达证明。

base X=0/Z=.87m的1cm采样最深接触点Y：下-1.25m、左/右-1.41m、
上-1.68m。纯运动学、不含障碍，不是箱体插入深度或连续可达区间。
侧向90/270使本.55×.40×.25箱体高度变.40m，超过fixture上层.28m；
因此可作入口外中间姿态，不可保持该姿态完整进入上层。
+270与-90终态相同但路径不同，未认证完整270度路径。

研究默认scene(container base Y约-1.5)与deploy_update约-1.059分开记录。
部署配置+同一合成下层fixture，找到接触中心(-.8,+.2,.87)m的180deg
带箱翻转，初始自转0deg，61个节点。源祖先运动界连续区间检查通过
5mm名义净空：892中点检查/476认证区间；节点腕角裕量最小87.4157deg，
Jacobian条件数最大9.6281。研究默认scene的另一局部路径位于
(-.8,-.4,.87)m，另有独立认证，不混用坐标。
部署相同63%几何交接位接触中心(-.490508634,-.232498198,.87)m，
朝上有1个名义5mm全臂/工具/箱体碰撞检查通过的逆解，
腕角裕量89.7444deg、Jacobian条件数7.0848。端点不代表误差包络通过。

部署入口对齐315点/方向，朝下/左/上/右30/28/34/33点存在无碰撞分支；
离散图不构成连通区域，绑定现有偏置抓取与合成下层。完整工具/传感器、
ULD顶/壁、下层、平台、地面、自碰撞均保留，仅原定义接触例外。
当前仍缺实际pick末态到翻转起点、翻转终点到交接位的连接，以及
时间参数化、物理执行与原误差包络。不能因此关闭MOTION-PHYSICS或
整体上层放置可行性。未启动Gazebo或真机，未修改产品代码和既有门槛。

完整输入/协议/失败原因/轨迹/区间证据/图/回放脚本只在primary：
`docs/status/evidence/uld_upper_layer_v1/orientation_reachability_g12_01/REPORT.md`
及inventory（93文件/23510889bytes，manifest、audit与两个profile分目录）。
worktree仍只保留本计划，无新增evidence目录。

## Reply -- eng/codex -- 2026-11-12 -- input-driven integration

Implement PlacementRequest and UpperPlacementPlanner in isolated worktree; exact
box-centre goals and selected support IDs drive multiple candidates. Confirmed
grasp is fixed for attached starts; full stage planner/worker/scorer/selector and
executor consume the same start mode. Source scene config is explicit, hashed,
and propagated to physical launch. Runtime YAML remains immutable per request.
203 source-bound behavioral tests pass, including2 sizes x2 targets, fixed-grasp,
invalid input, floating target and runtime margin changes. Full connected planning
and new physical execution are pending; no new execution success claimed.
Evidence: primary docs/status/evidence/uld_upper_layer_v1/request_integration_g12_01/.

## Reply -- eng/codex -- 2026-11-12 -- measured post-pick and push branches

Corrected source config/template pedestal and pickup geometry mismatch through a
shared configured_scene_models consumer (Gazebo/FCL/standalone fixture); real24-box
snapshot is planar (top height spread3.73e-7m). Captured actual vacuum attachment,
100mm controller lift and held post-pick state; no cargo pose commands. Fixture
starts at source-IK seal, so home-to-pick remains not_evaluated. Preserve measured
q and full grasp transform; nominal lift end differs by about.002rad.

Measured-state plans reach withdraw; expanded CAD push-face rolls reach push_contact.
Forward local push continuation fails arm/lower clearance or arm/camera collision.
Implement reverse constrained push-chain branch selection from fully screened
endpoints, with exact branch entry connection and unchanged forward certification.
215 behavioral tests pass. Latest search request_measured_search_g12_03 is ongoing;
no full upper placement or physical success claimed. G12 remains open. Evidence
only primary request_integration_g12_01 and request_* scoped runs. Worktree retains
sole plan and no new evidence. Prior interrupted searches are not complete campaigns.

## Reply -- eng/codex -- 2026-11-12 -- source88ae6842

Complete9-stage nominal chains obtained for original goal and goal+20mm containerX.
Found and fixed two remaining12-stage-only admission guards; diagnosed rejection
was before envelope evaluation, not an observed unsafe envelope. Added behavioral
coverage for attached suffix and incomplete suffix rejection.218 tests pass.
Independent saved-chain envelope diagnostic passes with1 push_pre reroute. Fresh
service runs proceed through envelope/scoring; physical execution pending. Prior
nominal paths are diagnostic artifacts only; current source hashes remain bound
per request, and source/model equality is required before physical execution.

## Reply -- eng/codex -- 2026-11-12 -- source186b142f / live state

Three fresh full planner requests pass: measured55cm original goal, measured55cm
goal+20mm containerX, ideal57cm size variant. Each produces1 complete scored plan
(target1 experiment), elapsed497.1/509.5/496.3s. Original goal robot lower clearance
14.7946mm, payload6.3741mm, support61.8182%, COM margin65mm. Not physical success.
First physical restart replay rejects before command: joint drift.0003016rad >
original.0001rad threshold, box translation.2008mm. Failure window durable.
Implement same-runtime replan-live with continuously monitored attachment hold,
owned planning subprocess, exact live request and unchanged start/drift guards;
read-only plan_artifact centralizes source/model/config/request validation.
220 tests pass. request_physical_g12_02 currently planning from its own real lifted
state; no stale replay or threshold relaxation. G12 remains open.

## Reply -- eng/codex -- 2026-11-12 -- clock wiring and effort-aware request chain

ca88562b adds source payload gravity/friction/damping necessary screens, full-path
winding variants,10mm free-carry planning clearance, actual controller tracking
position guard (.01rad), live-request input. Prior physical02 carry failed184mm
tool path deviation, attachment/FK agreement sub-micrometre; model estimates
J5 effort beyond source limit, not actual torque measurement. effort_search02
passes complete planning/score before10mm addition. Controller capture02 passes
actual lift/hold, max position error.003105rad.229 offline tests pass.

Clock03 failed pre-motion native backlog. Nonblocking service pumping and native
PostUpdate unpaused-step publication fix clock/duplicate-state wiring, preserving
1ms contact and5mm execution gates. New native library/fixture keep old artifacts
intact. pause_rehearsal04 passes actual hold/pause/resume, native maxgap1ms,
no duplicates or missing steps. physical04 now plans from its own physical pick
state then executes; no complete new request-chain physics pass claimed.
G12 remains open. Evidence: primary docs/status/evidence/uld_upper_layer_v1/
request_integration_g12_01/REPORT.md and request_pause_rehearsal_g12_04.

## Reply -- eng/codex -- 2026-11-12 -- E-SLOW1 and independent feedback capture

06e55835 physical04 full request plan passes403.02s, physical carry stops at
.0100813rad tracking error (>unchanged.01). Slower runtime joint_speed_scaling
.02 yields735.34s nominal. E-SLOW1 engineering profile1200sim/3600wall/500MB
is separate from formal G12 profile, scored_units0; safety thresholds unchanged.
physical05 full plan passes407.31s. Actual carry37.43s reaches maxtracking.00314rad,
then stale-feedback116ms (>unchanged100ms), native stream1ms continuous.
Both failures preserve complete3001-sample native windows and source snapshots.

Feedback was on shared command executor; move it to owned read-only node/executor
thread, expose positive tracking-check count/maxage/maxerror, propagate capture
exceptions and stop before context/trace close. Actual ROS behavior test receives
without main spin and reports sink failure.230 tests pass (unit_tests28.log).
60sim-s initialized hold rehearsal request_feedback_hold_g12_01 is running before
next complete placement; no blind full-run repeat. New source not yet committed.
Physical05 does not demonstrate complete upper placement. G12 remains open.

## Reply -- eng/codex -- 2026-11-12 -- source14dad308 feedback rehearsal pass

request_feedback_hold_g12_01 passes60sim-s actual attached hold with full native/
scene monitor.11852 tracking checks, max feedback age21ms (<100ms), max position
error.00268536rad (<.01),62029 native steps maxgap1ms, capture complete, owned
stack stopped. This covers the preceding37.43sim-s shared-executor failure
interval once; not reliability or upper placement.230 tests pass. Commit14dad308
contains independent capture, positive metrics and behavioral ROS test.
physical06 starts fresh same-runtime request plan using E-SLOW1, then complete
9-stage controller execution. Formal G12 remains open.

## Reply -- eng/codex -- 2026-11-12 -- source6e701373 compute pacing / failure retention

physical06 passes complete planning400.806s, carry38.71sim-s then native
processing backlog126ms >100ms. Dedicated feedback remains fresh21ms and
tracking.00314rad. Full-scene callback max193ms. Replay200 preserved actual
pre-failure inputs with cProfile: full scene mean14ms (instrumented), native
contact mean.248ms; exact FCL distance dominates1.2s of2.985s. Evidence under
request_integration_g12_01/native_replay_before*. Not actuator saturation proof.

Failure06 raw pre-window missing28ms (first57.81 vs required57.782); capture
false retained honestly. Diagnostic ring previously retained only extra100ms,
then cancellation delayed trigger. Fix immediate failure-boundary trigger plus
independent configurable failure_capture_lag_s=1s. Behavioral tests reproduce
late trigger incomplete at.1s and complete at1s; capture occurs once before
serialization.232 tests pass. Source6e701373.

E-SLOW1 compute profile scene_pick_start_g12_04 real_time_factor=.4, native
integration still1ms.28 model XMLs identical to03; no physical or trajectory
parameter changed. Formal G12 budgets unaffected; no reliability claims.
physical07 fresh initialized live planning/execution uses this paced scene.
No further same-gate run occurred before capture instrumentation and replay.

## Reply -- eng/codex -- 2026-11-12 -- source31f7f85d instrument actual stalls

physical07 (.4 wall-clock pace, unchanged1ms physics) plans403.69s, carries
135.54sim-s, then native backlog104ms >100ms. Max callback386ms. Feedback
30ms and tracking.00314rad stay valid; no observed collision failure. New
capture works: complete3001 native samples153.047..156.047s,122583252B.

Replay200 actual pre-failure07 inputs: full check mean15.95ms/max19.05ms
with profiler, slowest individual distance1.67ms. Thus a single expensive
mesh query is not reproduced; long live stall mechanism unresolved. Do not
change collision algorithm on that hypothesis. Add bounded wall/thread-CPU
stage and cyclic-GC timing, without collection/physics policy changes.234
behavioral tests pass(unit_tests30.log), including GC callback teardown and
visible diagnostic truncation. Source31f7f85d. physical08 runs same paced
profile with instrumentation; no complete request-chain physical pass yet.

## E-EDGE1 design and actual08 outcome

physical08 source31f7f85d: complete planning405.107s; actual flip/insertion,
strict support, native detach, withdrawal/stability and143.31mm push occurred.
Failed strict horizontal-normal contact at planned source entry seam, depth
3.728um. Complete capture; no pass claim. Timings: GC83.8ms, collision95.9ms;
prior backlog not reproduced, reliability unresolved.

Add separate default-off experimental push-edge mode, superseding strict-only
admission solely for explicit E-EDGE1 (not formal G12). Actual two material
edges within.1mm, depth<=.05mm, both normal cones1deg, source-planned event
within10mm, same event<=1s (no reset), detached push only and independent
strict native top/bottom support required. FCL uses same edge geometry only
for that payload/lower contact; robot checks unchanged. Default/release
remain strict. Runtime YAML/hash binding. New behavioral wrong-side/body/
normal/depth/event/no-support/attached/timeout tests pass. Archived08 input
passes native+full checks only in this experimental mode; this is a replay,
not traversal or force safety. A fresh complete case09 remains to be run.


## Capacity forecast before execution09

08 uses489.25MB before ~38.5s remaining physical action;500MB insufficient.
Interrupt09 during paused planning (no upper execution), preserve existing
artifacts. SIGINT also closes ROS context; failure-tail spin throws, so09
capture/replay remainfalse and no summary; terminal/error/manifest survive.
Known cancellation capture defect, not a product-placement result.
Separate E-EDGE1 case10 uses750MB evidence limit; thresholds, physics and
source14e6f73a unchanged. Formal G12 budgets/seeds unaffected.


## Request-driven nominal milestone passed -- 577fda2d

physical10 source14e6f73a:80geometry candidates,first complete scheme,409.380s
planning; all9 actual-controller stages, real support/release/withdrawal, native
rigid-panel push and3s final stability pass. Independent14/14 audit passes;
final error1.21876mm/.0005096deg; min push support61.8263%,COM65.045mm.
Lower max1.39164mm/.04336deg below3mm/.5deg (not literal zero motion).
744029native1ms checked steps, no gaps; full scene10ms. Tracking.00313985rad,
feedback age36ms. E-EDGE1:55points,max11.0777um,21ms, below50um/1s; strict
load-bearing native support independent of edge points. Capture/replaytrue,
536873995B, all archived source hashes match.

Readout initial-count audit corrected from guessed inclusive baseline to source
semantics: baseline excluded; failed native attempt increments before accepted
stamp advances. End=max(last accepted,failure stamp); no gap tolerance widened.
Actual08 stays rejected as incomplete placement; actual10 accepted all14checks.

Current577fda2d afterward fixes ROS-context-closed tail capture to keep failure
summary/incomplete flags; picks stricter normal limit of config/policy. Both
limits1deg in actual10, so nominal behavior unchanged.242tests pass in
unit_tests34.log, including shutdown/race and stricter.5deg versus.75deg normal
behavior. Profiles and public contract/lifecycle README committed. Worktree
retains sole plan and no evidence; all dumps remain primary. Sim stopped.

Current user-request ideal nominal milestone achieved; do not close parent G12.
No camera/irregular support/hardware/force/robustness/reliability claim.
Evidence: docs/status/evidence/uld_upper_layer_v1/request_integration_g12_01/REPORT.md,
physical10_audit.json,physical10.png,completed_case_hashes.json and sibling
request_physical_g12_10.


## Multiple positions and push postures -- 2026-11-12T23:30:00+08:00

Frozen source 577fda2d yielded four distinct complete nine-stage nominal schemes:
depth -20/+20mm and lateral +20mm with push spin 180deg, plus the original target
with push spin 0deg. All preserve measured attachment, actual start joints, OCC
and upward insertion. Artifact audit: 43/43 pass. Minimum arm clearance 10.226mm,
payload clearance 5.102mm, geometric support 61.818%, COM support margin 65mm.
New physical execution is not_evaluated. This is local coverage, not a full
workspace, singularity or reliability study. Box yaw 90/270 violates long-edge
insertion; yaw 180 yields no candidates with this fixed attachment.

Three planner calls finished normally. A surplus positions call was explicitly
cancelled during its second attempt after the campaign obtained four schemes;
its completed first plan passed audit, while its request manifest correctly
remains incomplete. Startup config failures and interruption diagnostics are
preserved. No producer code changed. The sole plan now proposes nested goal /
push-posture scheduling and per-action quotas, with MoveIt beneath the task
policy; those scheduler changes are not implemented. No simulator was launched,
no workers remain, and the worktree retains one plan and no evidence. Formal
G12 remains open.

- docs/status/evidence/uld_upper_layer_v1/multi_scheme_g12_01/REPORT.md
- docs/status/evidence/uld_upper_layer_v1/multi_scheme_g12_01/audit.json
- docs/status/evidence/uld_upper_layer_v1/multi_scheme_g12_01/aggregate.json


## Depth and two-row outcome -- 2026-11-12T23:58:25.803989+08:00

Frozen source577fda2d: four complete nominal nine-stage schemes pass. Original
and entrance-all-layers column-removed layouts both reach hull-max centre
X_container=.465 (base Y~-1.524), leading face base Y~-1.799, depth1.485m.
Near row at X_container=-.105 (base Y~-.954) also passes with far row retained
as occupied obstacle and20mm gap. Maximum depth rows2, vertical upper layers1
for550x400x250mm/8kg; reduced near final support75.3939%, allowing front overhang.
Reduced old lane fails source joint2 effort; support-derived lateral shift
~89mm finds a passing lane, with no threshold/mass/grasp/actuator changes.
Source-derived gap20mm replaces diagnosed failed10mm envelope gap; original
failure and cancelled tails preserved. Audit36/36; four normal successes,
two bounded failures, two explicitly incomplete cancelled calls. All new
physics not_evaluated. Reduced far motion1267.337s exceeds current1200sim
execution timer: nominal plan does NOT establish runnable execution with that
unchanged policy. No source code changed, sole plan only in worktree, evidence
primary-only. Full G12 remains open; no sim launched.

- docs/status/evidence/uld_upper_layer_v1/depth_rows_g12_01/REPORT.md
- docs/status/evidence/uld_upper_layer_v1/depth_rows_g12_01/aggregate.json
- docs/status/evidence/uld_upper_layer_v1/depth_rows_g12_01/two_rows.png


## Posture/point prior consolidation -- 2026-11-13T08:59:40.572077+08:00

Read-only study on producer577fda2d; no new motion searches or simulation.
Catalogue9 nominal plans (8 nominal-only plus1 historical native-physics case),
4 sparse TCP IK atlases, full box/TCP handoff/push SE3 and source hashes.
Current/old matching robot-local joint XML signatures agree; this only permits
seed use, never collision certificate reuse. Fixed Link6 descendants include
panel, adapter and sensors: derive clearance projection from source meshes and
confirmed attachment, rather than summing nominal link lengths.
For current550x400x250mm measured attachment and5mm margin, fully-under-ceiling
required support-to-ceiling gaps: down607.803mm, sides405mm, up255mm.
Current284.001mm gap admits only up among these four axis-aligned modes. At
entrance/partial ceiling overlap use exact geometry; do not apply this threshold
as a global exclusion or arbitrary-tilt impossibility proof.

Design only, not implementation dispatch: UpperPlacementPrior.query receives
current request and allowed goals, returns immutable mode hints, joint seed
sets, route templates and candidate ordering with identity/evidence scope.
Keep indexed archive private/read-only. Per-request hints expire when snapshot,
start, attachment or config changes. Re-solve exact IK and revalidate whole-arm
paths, support, payload, uncertainty and duration before scoring/admission.
Sparse failed samples lower priority only; expand/fallback ordinary search.
Preserve runtime-configured thresholds, actual attachment and allowed goals.
Reduced far plan1267.337sim seconds still exceeds1200s motion budget; never
upgrade it to executable under that unchanged policy. No performance claim.

Consolidation verification: script assertions pass9/9 nominal records,
8 nominal-only/1 historical physics case,4 atlases, unchanged referenced hashes,
up-only current-height check and known duration rejection. Audit and report:
- docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/REPORT.md
- docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/catalogue.json
- docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/geometry.json
- docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/atlas_index.json
- docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/audit.json

Only the existing worktree plan is changed there; evidence remains primary-only.
Formal G12 remains open. A future prior-enabled timing comparison requires a
separate frozen workload/repetition/acceptance definition before dispatch.
