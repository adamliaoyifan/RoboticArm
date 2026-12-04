# 2026-11-11 -- joint-grasp-top-domain

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-1-DOMAIN
- depends_on: ST-1-CONTAINMENT
- revision: ef0e456e
- generation: 1
- plan_revision: e7d9a0a1
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 10:49 -- codex/gpt-6

ST-1 prerequisite: construct conservative whole-cell same-face top domain from admitted image mask, plane labels and acquisition transform; do not treat majority membership as containment. Wire full-footprint necessary condition into evaluator without relaxing quality. Behavioral tests must reject holes, out-of-image and stale/malformed geometry, accept a full planar interior, preserve existing quality gates. Save source-first pytest logs/JUnit under goal evidence; this does not close directed grasp or ST-1.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `src/luggage_perception/luggage_perception/suction_height_map.py`
- `src/luggage_perception/luggage_perception/suction_patch_evaluator.py`

## Open

- ST-1 prerequisite: construct conservative whole-cell same-face top domain from admitted image mask, plane labels and acquisition transform; do not treat majority membership as containment. Wire full-footprint necessary condition into evaluator without relaxing quality. Behavioral tests must reject holes, out-of-image and stale/malformed geometry, accept a full planar interior, preserve existing quality gates. Save source-first pytest logs/JUnit under goal evidence; this does not close directed grasp or ST-1.

## Claim -- eng/codex -- 2026-11-11 10:50 -- codex/gpt-6

- started_at: 2026-11-11T10:50:14+08:00
- claimed_generation: 1
- claimed_plan_revision: e7d9a0a1
- claimed_dependencies: ST-1-CONTAINMENT=1

## Reply -- eng/codex -- 2026-11-11 11:22 -- codex/gpt-6

Strict observed-support prototype committed at `70f8b561`. It preserves the
winning connected patch and projects whole cells without filling holes. Focused
regression: 93 passed, 1 skipped. Existing planar dropout fixture at seeds 0/1/2
admits zero of 2240 scanned 180 mm footprint centres each: captured boundary
arrays in `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/dropout_01/`.

User permits bounded internal dropout handling in principle but explicitly
requires discussing bounds before implementation: no target-driven hardcoding
or unavailable online priors. No reconstruction or live evaluator adoption was
implemented. This claimed unit remains incomplete pending that policy and
directed-footprint integration; prototype tests do not close ST-1.

Current source-established inputs: detector exact-stamp depth, intrinsics,
acquisition TF, optional same-stamp instance mask, else bbox region; dynamic top
plane labels and connected patch. Config default backend is yolo_world, but no
live runtime backend was verified. A bbox, convex hull or fitted rectangle is
not an observed outline. Unknown-only holes cannot be proven physical or sensor
dropout from planar neighbours alone.

## Reply -- eng/codex -- 2026-11-11 12:03 -- codex/gpt-6

User confirmed aligned RGB-D and optional LiDAR, then explicitly selected
pre-grasp active views because both sensors are wrist-mounted. Decision recorded
at `489aedfc`. Carrying/wrist rotation is not a new sensor-to-box viewpoint.
Additional unloaded observation motions must be independently collision checked;
the subsequent complete operation starts from the resulting actual q and fresh
observation identity. No numeric reconstruction threshold or inference-only
contact admission was approved. Actual association/registration and observation
adoption remain to implement; this unit remains open.


## Progress -- eng/codex -- 2026-11-11 13:08 -- codex/gpt-6

User clarification pending via in-session async question: first version may fuse only directly measured pre-grasp views and retain remaining missing support as unknown, with plane-inference rules deferred until measured calibration/error/dropout evidence exists. No answer yet and no inferred-support admission implemented. Existing strict prototype is not a complete fusion/provider implementation. Native joint planner work continues independently.

## Progress -- eng/codex -- 2026-11-11 13:29 -- codex/gpt-6

Observed top-domain transport prerequisite: opt-in same-acquisition output,
immutable complete support bitmap/digest and exact nanoseconds, explicit invalid
current result rather than old-frame reuse. Generated messages build passed;
173 focused tests passed, one existing optional latency benchmark skipped.
Evidence: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/transport_02/`.
This preserves legacy decisions and does not finish directed quality, fusion or
planner adoption. No numeric inference policy was implemented. See role note
`docs/agents/eng/2026-11-11_1329_observed-suction-domain-transport.md`.

Transport prerequisite implementation commit: `68999eb3`. Role/discuss notes remain in the primary workspace coordination tree (ignored by repository policy).

## Progress -- eng/codex -- 2026-11-11 13:35 -- codex/gpt-6

Actual directed contact-footprint necessary gate now projects the configured rectangle plus existing margin from the exact 3D contact frame into the observed whole-cell support. It checks interior holes/edge notches, not corners only. Six-suite regression: 120 passed, one optional latency benchmark skipped. Evidence: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/contact_pose_02`. Role note: `docs/agents/eng/2026-11-11_1335_directed-contact-footprint.md`. Surface quality and fusion remain unimplemented at this new boundary; no inferred support admitted and ST-1-DOMAIN remains claimed/open.

## Implementation checkpoint -- eng/codex -- 2026-11-11 13:38 -- codex/gpt-6

Next bounded unit: measurement-bound directed-contact quality query over actual projected physical footprint, sharing existing surface gates and recording effective runtime-policy hash. No inference/filling or live acceptance change. Required deterministic observations: ideal full-plane accepts multiple directed angles and exact subcell requested UV without snapping; rotated non-square footprint excludes quality defects outside actual polygon and rejects the same defect when rotated over it; missing support, stale domain/geometry/model and nonconvergence/deadline refuse without permission. All collected existing quality/geometry/node regression cases must pass; retain source/input/quality masks and outputs at evidence stage boundaries. A bounded mask-stability refinement limit is compute budget only, not a physical hole-filling threshold. Root ROS callback/adoption remains a separate required integration, not implied by a kernel test.

## Progress -- eng/codex -- 2026-11-11 14:01 -- codex/gpt-6

Directed contact quality and optional read-only EvaluateDirectedSuctionV2 are implemented, sharing effective existing quality gates with actual projected footprint masks and exact subcell UV. Receipts pin domain/samples/effective-policy identity; a fitted pose must stabilize its sampling mask and still satisfy full support including margin. Final regression 158 passed, one optional latency test skipped. Native ROS positive/negative CDR and terminal teardown captured at `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/directed_service_01/`. Earlier failures and raw acquisition reproduction preserved. Role note: `docs/agents/eng/2026-11-11_1401_directed-suction-quality-service.md`. No inference/fusion or root planning/execution adoption claim; this unit remains open.

Directed-quality service implementation commit: `9784cb50`.

## Progress -- eng/codex -- 2026-11-11 14:31 -- codex/gpt-6

Directed quality now has a real planning-side service consumer. Final gate:
288 passed, one redundant older native fixture skipped; the new native client
transport passed and teardown is terminal. It validates query/acquisition/domain/
policy/sample/receipt and full support, preserves actual fitted pose, derives
shared G and normal-aligned pick references. Late requests retain the backend
slot; invalid batches yield no partial contacts. Evidence and exact failure
fixture are under `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/contact_consumer_04/`
and `contact_consumer_03/matrix_failure/`. Role note
`docs/agents/eng/2026-11-11_1431_joint-operation-contact-consumer.md`.
Production candidate/root preparation and execution adoption remain unfinished;
no claim of full ST-1/3 completion, qualified atlas or deployment performance.

Directed contact consumer prerequisite commit: `6df7df34`; existing claims remain open.
