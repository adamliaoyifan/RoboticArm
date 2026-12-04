# 2026-11-11 -- Retained same-box measured top evidence for actual contact

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-FROZEN-CONTACT
- depends_on: ST-4-REVALIDATE
- revision: 760074591c71094208d8e589cee1987757548ee7
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 17:48 -- codex/gpt-6

User approved reuse of the same box frozen pre-grasp RGB-D top data with measured attachment, never reinterpret acquisition frame or substitute a new wrist frame. Implement bounded immutable evidence ownership, explicit request/observation/domain/model/policy/samples binding, non-renewing retention and revocation; typed retain and actual-contact check services in actual detector registration and node-side transport. Actual footprint and margins must be entirely directly observed; reevaluate existing surface quality on cells intersected by actual measured rectangle, preserve pose. This supplies necessary observed support/quality, not confirmation of physical seal or motion permission; actual attachment/provider/certificate/native checks remain mandatory. Do not invent contact-height/angle tolerance or a hole-filling threshold. Retention caps are resource policy only. Acceptance: named deterministic synthetic observed-input positives pass, changed support/quality/identity/model/expired or revoked records refuse, new-frame replacement does not replace pinned samples, read does not renew TTL, same-box frame transport respects measured full transform. Typed generated CDR and actual isolated ROS RPC match records. One execution/case, AND functional gate not per-box reliability. Capture lossless input top-domain/samples/model, original and actual G/pose, request/response CDR and outcome/checksum; preserve failed case before changes. Evidence ST-4-FROZEN-CONTACT, <=128MiB each, <=256MiB total, no Gazebo/hardware. Required capture health: joined IDs/hashes and clean executor shutdown. Production preparation/execution adoption is still a separate integration requirement, not closed by this component.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`

## Open

- Implement perception-owned frozen same-acquisition evidence retention and actual-footprint surface recheck through typed ROS services; no inferred support, refitted actual pose or actuator effects.

## Claim -- eng/codex -- 2026-11-11 17:48 -- codex/gpt-6

- started_at: 2026-11-11T17:48:27+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: ST-4-REVALIDATE=1

## Result -- eng/codex -- 2026-11-11 18:14 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T18:14:16+08:00
- revision: 5c0fdd9da1dacf297a35baaff0d599a513529d45
- tests: 60 new tests; 194 regression pass / 2 opt-in skips; 26 real ROS request-response pairs; 50 frame baseline cases pass; source/install parity and teardown pass
- summary: Frozen same-acquisition measured top evidence and actual footprint/quality service/consumer port; no new inference/contact tolerance. Production prepared-plan binding and execution adoption still required; entire ST-4 remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-FROZEN-CONTACT/service_04/summary.json

