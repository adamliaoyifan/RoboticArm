# 2026-10-22 -- Phase-two executor failure diagnosis

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_status: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
## Summary

User-directed continuation from integration worktree `8550f7a2`: identify the
executor exception before continuing phase-two functional closure. The prior
summary's claim that attempt A lost executor feedback is contradicted by the
preserved monotonic receive timestamps. Diagnosis and bounded continuation
are authorized directly by the user; this is not a claim of an older mailbox
generation with different acceptance.

## Acceptance and procedure

- Offline: replay the exact attempt-A joint ring through the unchanged
  handoff algorithm. Compare receive age, position/velocity, plugin physical
  rows and cleanup chronology; distinguish malformed input, algorithm error,
  callback exception and physical nonarrival. Missing historical exception
  frames remain unknown, never inferred from a truncated footer.
- Real ROS executor tests without Gazebo: normal callbacks stop before node
  destruction; a deliberate callback exception preserves full traceback and
  running-phase identity, remains fatal, and leaves no worker thread.
- Live: one non-scored n=3 inch20 seed-0 suite, headless domain 7, gain 0.8
  verification, scene rebind and 180s search/client budget as previous phase
  two. Attachment max age 60s and all motion/settle/verify gates unchanged;
  prior disabled and reported untested. Pass requires three verified,
  committed, map-confirmed boxes, MAX_BOXES, exit 0, no runtime executor
  failure. AND over three units; one suite does not estimate reliability.
- Before launch freeze the code revision, verify installed driver identity,
  record dirty state and configuration. Preserve manifest, launch/driver
  logs, executor lifecycle/crash, suite/dumps and plugin binary streams under
  `docs/status/evidence/occ_owner_b1/executor_root_cause_20261022/`.
  These cover the failing callback/state boundary and the upstream plugin
  stream. Existing recorder window retains the physical trajectory; no
  repeated uninstrumented scored attempts. Startup is not a product pass.
- Stop only the owned process group and recorder after the driver ends.

## Findings so far

Attempt A accepted 144 samples during the entire 6s wall-clock gate; the last
arrived 17.3ms before its deadline, maximum receive gap 101.9ms. Simulation
advanced 1.438s. Physical plugin position agrees with the final error
0.127389rad. First tolerant physical sample is 0.907s wall after the deadline,
after failure cleanup deletes the current box. This does not certify loaded
hold. Exact historical thread exception type was not preserved.

52 focused tests pass. A 5+5 minimal executor shutdown probe reproduced no
exception in either teardown order; it cannot explain the historical footer.
The pack driver's missing ordered cleanup is repaired using existing
`eval_lifecycle.close_driver_workers`; lifecycle phase/traceback is durable.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3`
- `docs/status/SESSION_SUMMARY_20261022_phase1_diag_budget.md`
- `docs/status/evidence/occ_owner_b1/executor_root_cause_20261022/manifest.json`
- `docs/status/evidence/occ_owner_b1/executor_root_cause_20261022/replay_result.json`
- `docs/status/evidence/occ_owner_b1/executor_root_cause_20261022/clock_alignment.json`
- `src/luggage_gazebo/luggage_gazebo/driver_executor.py`

## Live reproduction and next diagnostic window

Live `live_20261022_144145`, code 62e3e9ca, planned/authorized the first box and
executed transit, then reproduced HANDOFF_SETTLE_TIMEOUT with a healthy
executor. 140 samples, last receive 8.101ms before deadline, final error
0.129308rad; normal executor spin_return, no crash file. Stack stopped and
residual process inspection empty. This disproves the claimed executor-crash
cause for the same current failure. It does not prove the physical cause.

Next non-scored diagnostic suite retains the already-failed state before
ClearCurrentBox for at most five sim seconds or thirty wall seconds, whichever
comes first. Verdict and thresholds are fixed before retention; no new goal,
vacuum command, pose update, collision shape, or safety threshold is introduced
by capture. Observation contact sensor uses the existing spawn SDF hook, all
five box collisions, and raw transport capture with its per-stream 8MiB cap.
Record fresh joint/vacuum states and plugin streams before cleanup to test
whether physical nonarrival persists while the box remains. Empty contact
streams explicitly do not prove contact absence. This is a diagnostic run,
not a performance comparison or scored n=3 success-rate measurement.

## Pre-cleanup window result

At 58827abb, `live_20261022_145336` reproduced first-box handoff failure,
executor normal. While the box remained attached for 5.002 sim-s, error grew
0.152440 -> 0.286922rad; zero of 500 plugin physical samples passed 0.01rad.
Raw contacts identify the box body against S20 elfin_link2 collision, 542
complete blocks over sim301.571..302.112. Transport byte caps were reached,
so contact coverage is only that prefix; physical/joint coverage spans the
whole retained window. Original gain-only/blackout conclusions are withdrawn.
No motion/verification/collision gate was relaxed. Both actual suites packed
zero boxes; all agent-owned sim/ROS processes stopped.

Next independent work remains within this goal: compare the exact certified
trajectory and frozen payload to the physical joint/box/arm boundary, locate
the first divergence, fix the established mechanism, then rerun the unchanged
n=3 functional gate. Do not simply whitelist elfin_link2 or increase timeout.
Historical truncated exception type remains unproven, separately from the
confirmed teardown-order defect and real loaded physical contact.

All 406MiB of raw inputs, binary captures, logs and summaries have also been
copied to the primary workspace's identical
`docs/status/evidence/occ_owner_b1/executor_root_cause_20261022/` path, so raw
preservation does not rely on the `/tmp` worktree. Current integration tip is
`b4bcf029`; 55 focused tests pass. This work item remains active: n=3 closure
and the exact certification/physical discrepancy have not yet been solved.

## Continuation: nominal geometry and original selection boundary

At b4bcf029, offline FCL 0.7 mesh/box replay checks all 515 untruncated nominal
knots and 542 physical states against the real five-box spawn SDF and link2
URDF STL. Three nominal knots collide (first #510, elapsed258.215s); 24 sampled
physical shape pairs collide. Tool-to-physical-box transform is constant to
8.9e-16 matrix delta in the follow trace. This is a physical-geometry replay,
not proof of which payload the original certifier used. Positive/negative
unit-box controls pass (overlap true; separated surfaces distance1m).

The original summary omitted measured grasp quaternion. At 06e2088a add exact
request JSON and original response CDR capture, plus an explicit diagnostic
selection-only mode. Procedure:
`PHASE2_SELECTION_ONLY=1 bash scripts/g3/n3_functional_run.sh`.
Same startup/pick/180s selection and frozen gates; after successful selection
stop before any carry leg. Diagnostic acceptance is original payload dims,
grasp, scene/request identities plus successful response CDR, with zero carry
submissions, not packing success. Preserve physical attachment trace, spawned
SDF, plugin capture and all logs; owned teardown remains required. One
diagnostic unit, no reliability aggregation or performance comparison. 25
focused selection/executor/handoff tests pass before launch.

## Original-payload diagnostic result

`live_20261022_151711` captured original request and successful response and
stopped with DIAGNOSTIC_SELECTION_CAPTURED, zero carry submissions, zero
packed, normal executor shutdown, owned stack stopped. On the same response's
337 first-leg knots: physical SDF/captured physical grasp collides at 15
knots; exact measured request dimensions/inverse grasp has zero colliding
knots and minimum sampled clearance3.840092mm against link2. Both box-axis
frames are explicitly transformed. This establishes the missing conservative
envelope between the structurally valid measured point estimate and physical
geometry. It does not certify the entire path between knots or establish the
type of the historical truncated executor footer.

Next: derive an observable uncertainty bound, keep nominal packing dimensions
separate from the conservative collision envelope, bind geometry parameters
to certification identity, verify boundary behaviour, then resume unchanged
n=3 success criteria. Do not inject physical/catalog geometry into planning,
whitelist link2 or silently reinterpret unused policy fields as frozen gates.

## User follow-up: rectangular uncertainty envelope (2026-10-22T15:30:30+08:00)

Read-only assessment at integration revision `849cec0d`; no simulation or
product changes for this follow-up. The user's proposed attached rectangular
envelope is appropriate, but no calibrated online coverage bound was found in
the inspected detection/attachment contracts.

`luggage_perception/eval/detection_accuracy.py` already compares measured and
reference boxes, resolves W/D axis ambiguity, and reports signed size errors,
position/yaw errors, footprint IoU and aggregate absolute-error P50/P95.
These are evaluation facilities, not a calibrated per-detection uncertainty
output. `DetectedLuggage.msg` has nominal dimensions, validity and confidence
fields but no size/pose error bound. Top confidence is point-count based;
support confidence combines side coverage and inlier count. Neither is a
probability that the physical luggage fits inside an attached primitive.
The estimator's 0.5-percent edge trimming includes a uniform-density bias
compensation; that is not a guaranteed outer bound either.

Proposed implementation contract, pending calibrated measurements:

- Retain nominal dimensions for estimation/packing semantics and add an
  explicit collision envelope plus calibration identity. At confirmed attach,
  freeze the tool-relative measured grasp and envelope together; all carry
  planners, scene objects and certifiers must consume the same frozen geometry.
- Bound six face undercoverage in the measured box frame, accounting for size,
  center, orientation, sensor/TF and grasp-transform uncertainty. Hidden sides,
  wheels/handles and later slip require observed coverage or a validated bound;
  repeated-frame stability alone cannot establish accuracy.
- A symmetric per-axis face margin m gives dimensions d+2m. Asymmetric face
  margins also preserve a cuboid but shift its center by (m_plus-m_minus)/2;
  preserve the actual measured grasp and represent that shift explicitly.
- Calibrate whole-envelope coverage on independent labeled cases grouped by
  box shape, range, view/occlusion and sensor profile; separate calibration
  from held-out verification. Six independent marginal P95 values do not
  establish 95-percent whole-box coverage. Log joint coverage, sample count,
  failure cases and statistical confidence before claiming a probability.
- No numeric margin or coverage guarantee is established by the present
  single-scene discrepancy. Sim geometry is evaluation-only, never a live
  planning input. Real-hardware calibration requires independent reference
  measurements. Missing/out-of-profile calibration needs an explicit
  not-evaluated/refusal outcome or separately validated conservative profile.

This response records a design assessment, not phase-two completion or a
resumption of the paused live campaign.

Pointers: integration `src/luggage_msgs/msg/DetectedLuggage.msg`;
`src/luggage_perception/luggage_perception/eval/detection_accuracy.py`;
`src/luggage_perception/luggage_perception/top_support_estimator.py`;
`src/luggage_perception/luggage_perception/luggage_box_estimator.py`;
`src/luggage_planning/luggage_planning/planning_scene_client.py`.

## Planning envelope implementation — 2026-10-22T16:38:11.324769+08:00

Implementation commit `9fd5829e`, evidence commit `e7743bf0`, plan `1ce56843`
in `/tmp/elfin-master-pack-baseline-g3`. Diagnostic bounds use user-selected
+/-5deg yaw, 50mm per-face size and +/-100mm tool-axis translation. Editable
YAML is exposed via `payload_envelope_config` launch parameter. Nominal
measurement/grasp retained; continuous extrema envelope binds attachment digest
and propagates through slot/corridor/graph/scenes/certifier. Link2 remains blocked.

Offline: physical solid coverage40/40 vertices across5 convex cuboids, min
slack0.147472m; all15 known colliding knots rejected (new envelope165/337).
237 focused tests plus1 additional positive mocked propagation test passed;
3 packages built and installed config/module/launch wiring checked. Two stale
baseline test fixtures reproduced then corrected without runtime policy edits.

Acceptance is incomplete: saved DESCEND endpoint envelope penetrates the floor
halfspace by0.100013323m; ideal floor-touch slots conflict by150mm. Production
entry rejects before edge planning. No new physical route/inter-knot acceptance
or n=3 claimed, no sim started. User choice pending on retaining bounds and
accepting infeasibility versus separate controlled-contact design or revised Z
bounds. No mailbox completion because full acceptance remains unmet.

Evidence: `docs/status/evidence/occ_owner_b1/payload_envelope_20261022/REPORT.md`
and `manifest.json`, mirrored durably to primary. This does not explain all
historical anomalies. Helper `scripts/agent_reply.sh` is absent in primary;
this Reply uses the existing mailbox flock and append-only semantics.

## Envelope blocked audit — 2026-10-22T16:41:33.444285+08:00

Blocked audit: same floor/uncertainty conflict persisted across the initial implementation turn and two automatic continuations. Current worktree remains e7743bf0; configured bounds remain yaw5deg, per-face50mm, tool-translation100mm. Saved endpoint floor0.530m versus envelope minimum0.429986677m remains outside hull. No user decision revising bounds or specifying controlled contact/release has arrived. Previous turn was no progress, not a live-process wait. Independent implementation/coverage checks are complete; the required new physical route, inter-knot validation and n=3 remain not_evaluated. Goal is blocked, not complete; no runnable completion event is recorded. Resume requires resolving the placement-contact/bounds conflict. Evidence: docs/status/evidence/occ_owner_b1/payload_envelope_20261022/original_goal.json and REPORT.md.

## Z5mm closed-loop diagnostic — 2026-10-22T19:19:47.664044+08:00

G2 implementation01900d92 (Z5mm and explicit placement slot-filter bypass),
pre-pick failure-cause preservation752e1835, offline attributionf23fab94,
evidence84fe9c8d. 102 envelope/route/capture tests plus11 driver tests pass;
installed build verified. Live01 startup failed before motion; live02 pre-pick
COMPUTE_TIMEOUT masked an unknown ContractError; capture repaired before rerun.
Live03 at752e1835 completed pick/vacuum, then PLANNING_BUDGET_EXHAUSTED:
1 attempted/0 packed,332 of791 slots tried,177.582s select,0 carry submissions.
331 rows fail staging_endpoint/no_valid_staging. Config/switch confirmed live.
Native FCL replay of exact21 saved states (start+20 staging) finds envelope
collision with links1/2 atall20 staging states; nominal model hits16. Start
clear of tested link1–4 payload contacts. This is limited candidate coverage,
not proof of global route infeasibility and not an executed collision.

Closed-loop success remains unachieved. User clarification pending whether to
retain bounds and expand staging search, revise XY/size bounds, or stop at this
experiment. No automatic reduction of bounds or collision permissions. All
owned sims stopped and no Gazebo/bridge residuals observed. Full140MB live03
bundle and other attempts copied durably to primary; compact evidence committed.
Pointer: docs/status/evidence/occ_owner_b1/payload_envelope_g2_20261022/REPORT.md.

## G3 percent/downward envelope — 2026-10-22T19:57:00+08:00

User-directed G3 completed at evidence commit `702e3c44`: W/D measured-size
growth is10 percent total/symmetric, H growth10 percent plus5mm attachment
error is one-sided away from suction (world `-Z` under the supported tool-down
contract), XY100mm range removed, yaw+/-5deg retained. Implementation
`99989272`; replay tool `63af7842`; 113 focused tests and three-package normal
install build pass. Saved-case envelope fell from849.7x684.4x327.5mm to
595.5x413.7x244.3mm. Offline old-state FCL changed20/20 collisions to19/20
(nominal16/20).

Frozen live02 attempted1 box and packed0: PLANNING_BUDGET_EXHAUSTED after
180.716s selection,117/791 slots,63 staging endpoint failures,49
NO_FEASIBLE_ROUTE,54 route builds,0 carry segments and0 certification. This is
measured progress beyond G2's all-anchor refusal, not functional closure.
live01 was a zero-case WRONG_OVERLAY caused by symlink install; normal install
repair was verified before live02. All owned simulations were torn down. Full
142MiB evidence copied to primary at
`docs/status/evidence/occ_owner_b1/payload_envelope_g3_20261022/`; report and
manifest are committed. Capture marks current expanded-URDF bytes absent while
the response semantic hash matches the G2 captured URDF.

## Collision direction analysis — 2026-10-22T19:31:35+08:00

User requested Z-inflation attribution and failed-slot collision figures. Offline only;
product/online config unchanged. Evidence commit51b11d12 (baseline84fe9c8d).
Native FCL replay of20 saved staging states: nominal16 collide; full20; removing
Z-position5mm20; removing allZ margins20 (all link2,16 link1); onlyZ17; removing
only upward55mm20. Thus upward inflation is not necessary for all20 to fail.
331 of332 tried slots map to20 unique full-precision configurations; one
NO_FEASIBLE_ROUTE row has no saved staging endpoints. Figures show sampled
contacts, not executed trajectory collisions. Original16/20 and20/20 counts
reproduced by assertions. Figure inspection complete; no sim started.
Evidence: `docs/status/evidence/occ_owner_b1/payload_envelope_g2_20261022/collision_viz/REPORT.md`; all20 montage, slot map, ablations and exact JSON/CSV
are copied to primary workspace. Prior paused closed-loop work was not resumed.

## Historical provenance

Imported from `docs/agents/eng/2026-10-22_1440_phase2-executor-root-cause.md`; original SHA-256 `e1b191c74baf5e441b05aaa0a4f315cb49296a3f068c2194accab3c79aa49a65`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_status`: unknown. No valid original role-note status; missing status cannot prove completion. Imported conservatively as open; original body claims remain attributed.
