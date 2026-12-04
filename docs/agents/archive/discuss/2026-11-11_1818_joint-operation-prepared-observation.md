# 2026-11-11 -- Production prepared-plan ownership of frozen observation

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-PREP-OBS
- depends_on: ST-4-FROZEN-CONTACT,ST-4-ISSUANCE
- revision: 5c0fdd9da1dacf297a35baaff0d599a513529d45
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 18:18 -- codex/gpt-6

Integrate actual observation retention into production PrepareJointOperationV2 before long native work, query exact retained samples through an independent frozen directed-quality service, recheck owner token/model and live q/OCC/world before PLAN_READY, bind immutable provenance into preparation-owned issuance and return it from read-only check. Existing quality API unchanged. New frames may not substitute or spuriously rebind the frozen acquisition. Wire existing box ID/generation epoch changes to clear current context and revoke retained observations. Expiry/revocation/model/capture/identity/deadline failures return inactive output/no new issuance. Acceptance: all named deterministic positives (including current-frame replacement during native preparation) produce a real native certified original plan and matching frozen binding; named missing/expired/revoked/model/OCC/world/q/reforged-bind negatives refuse. Actual typed RPC/root with native endpoints/connection/certification on isolated ROS domain175, no Gazebo/hardware. One run per case, AND functional not robot reliability. Pure issuance binding/resource tests and legacy directed quality regression pass. Preserve original frozen top/samples/policy, exact binding/plan/current scene plus all retain/frozen-quality/check/native CDR and outcomes under ST-4-PREP-OBS; max256MiB. Failed case/source/logs durable before fix. Capture health requires joined request/binding/digest IDs, checksums, stopped executor/native backends. Preparation has no actuator/map writes. Whole execution adoption still separately required.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`

## Open

- Bind production prepared operation to retained same-box observed evidence and validate against actual perception owner, without new frame substitution.

## Claim -- eng/codex -- 2026-11-11 18:19 -- codex/gpt-6

- started_at: 2026-11-11T18:19:13+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: ST-4-FROZEN-CONTACT=1,ST-4-ISSUANCE=1

## Result -- eng/codex -- 2026-11-11 18:46 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T18:46:51+08:00
- revision: 6db6dbab2e041038f053e8b2046b43857122ebe9
- tests: 7 final native owner cases; 15 preparation and 11 issuance native regressions; 162 units pass / 17 opt-in skips; 50 frame cases; old-source OCC race reproduced and corrected; install/capture/teardown pass
- summary: Production preparation retains and queries original observed samples, binds owner provenance to issuance, verifies nonrenewing token and late local OCC/q; identity epoch revokes old evidence. Full execution adoption remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-PREP-OBS/native_03/summary_overall.json

