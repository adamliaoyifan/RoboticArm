# G backend freeze and O-only continuation

- author: codex/gpt-6
- status: user-directed freeze; G acceptance not completed
- frozen_runtime_revision: daf5126eba683dd162e083db1150c314a44c3530
- original_plan_revision: d255a4f7
- decision_date: 2026-11-15

## Current scope

The user paused G acceptance and directed subsequent work to O. This decision
supersedes the six-backend/source matrix and G capacity jobs in
POLICY_ATLAS_SENSOR_EXECUTION_20261115.md. Existing historical evidence and code
remain. No G-specific fixes, throughput tuning, full-chain acceptance or capacity
campaign is scheduled. Restart requires a new user scope decision and a new
source/install/model freeze; G is not certified by later O results.

Shared sensor, placement and MoveIt modules may change for O. A source freeze
records the G baseline, not a promise that shared HEAD remains byte-identical.
Record shared contract changes; do not add G compatibility work as an O blocker.
The freeze applies to this agent's work, not to other agents' unrelated changes.

## G progress and limits

| Area | Implemented/evidence | Qualification limit |
|---|---|---|
| Physical input | Explicit stationary/self-masked PointCloud2 ingress, acquisition-time TF and ray origin, separate optical-Z and LiDAR range semantics; component ROS node exercised | Does not establish full sensor throughput or task completion |
| Ray fusion | Endpoint hits retained, free-ray voxel intersections and unknown-behind-hit rules; deterministic oracle and source/installed149 tests plus22 subtests | No claim of physical accuracy or identical O/G probabilities |
| Owner and resolution | Selected O/G owner is mutually exclusive; integrated launch shares native resolution; G dense paging available | Not an O/G full-lifecycle equivalence certificate |
| Source consistency | Atomic source admission, live-token generation retention and reset/resource refusal; retention source/installed558 tests plus22 subtests | Network/full-model reliability not inferred from component results |
| Runtime reuse | Changed-but-compatible map content can retain plans with mandatory native checks | One historical complete box, not autonomous three-box acceptance |
| Diagnostics | Accepted/refused depth kernel counts, ray/hit/free and source/reason/timing retained; source/installed81 tests | VIEW_EMPTY diagnostics do not constitute map invalidation or full throughput qualification |
| Latest shared inputs | rgbd/lidar/rgbd_lidar selection; explicit static-world map age policy preserving acquisition times, identity/content/reset checks; commit f88a9f3c | Source179/installed196 are combined focused suites; 3x60s15Hz converter benchmark is not G fusion qualification |

Historical G full-model attempt04 (493a454c/build82) completed one box, then
refused box2 because the old1s acquisition-age gate saw a map at least51.547s
old after return-to-pickup. Exact box2 evaluator capture was incomplete; that
run remains incomplete. Later static persistence and diagnostics changes have
component evidence, but have not been requalified by a new G whole-chain run.
No new autonomous G three-box, three-source matrix or mixed capacity score
exists in this campaign. Historical enclosure issues stay open independently;
no simulated residual becomes an assumed hardware error or estimator tuning.

## Frozen evidence

- docs/status/evidence/policy_atlas_sensors/20261115/g_freeze_manifest.json
- docs/status/evidence/policy_atlas_sensors/20261115/P1_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_physical_semantics/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_atomic_source/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_pinned_retention/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_depth_diagnostics/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_full_model_04/REPORT.md

## O-only execution and acceptance

O+RGB-D observer_rgbd_auto04 on daf5126e/build_p4_scene01 has one functional
autonomous three-box pass: floor/floor/stack, no explicit stacking override,
three native departure certificates, complete hash-valid capture, clean teardown,
and zero recorded forbidden loaded/robot contact pairs. Third-box sampled
planning-enclosure coverage fails by8.189mm and remains separate, not waived.
It does not prove hardware qualification, optimal packing, or speed improvement.

Continue O+Livox-only then O+RGB-D/Livox using the exact observer rows in
integration_manifest_g4.json and unchanged capture/physical/terminal gates in
POLICY_AUTONOMOUS_INTEGRATION_20261115.md. G rows are historical, not runnable
current work. Final O integration requires all three O source modes, with
positive nonzero actual native integration for each selected modality, and
no optical OCC subscription in Livox-only mode. RGB-D grasp perception remains.
One job per mode is a finite functionality sample, not a reliability estimate.
Absent required boxes, sources or physical samples are not_evaluated.

Remaining O development includes measured downstream QUEUE_FULL investigation,
Atlas enhanced-artifact/controlled-replay tooling, and fair capacity ablation
and stop classification; these are not labelled verification-only. Preserve
floor-first/deep-first ordering, fallback reasons and finite search limits.

Capacity becomes O+Depth old/new paired seeds0/1/2, plus O+Livox-only and O+mixed
seed0. Freeze retention, baseline implementation and stop audit before scoring.
Atlas16-strata seeded comparison is unchanged and uses O evidence; missing
controls or strata remain not_evaluated. Existing no perception tuning, no
blanket size-ignore, no new padding or release/collision relaxation rules apply.
