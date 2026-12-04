# 2026-11-11 -- Frozen observed evidence for actual contact

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-FROZEN-CONTACT
- base_revision: 760074591c71094208d8e589cee1987757548ee7
- started_at: 2026-11-11T17:48:27+08:00
- completed_at: 2026-11-11T18:14:16+08:00

## Summary

Implemented perception-owned frozen acquisition retention and necessary actual-footprint support/surface-quality checks. Registered typed services in the detector and added a read-only planning port. New frames cannot replace frozen samples; no hole inference, actual-pose refit or guessed contact tolerance.

## Requirement

ST-4-FROZEN-CONTACT generation 1, plan 489aedfc. User approved reuse of this box's original frozen RGB-D top evidence under the measured grasp. Binding must retain world acquisition stamp, request/observation/box/generation/model/domain/sample/effective-policy identity. Whole physical footprint plus existing margin must be directly observed. Actual attachment/seal and source/native motion gates remain separate; component tests cannot certify production owner adoption.

## Changed

- `src/luggage_perception/luggage_perception/frozen_suction_observation.py`: copied immutable sampling ownership, bounded payload/record/lifetime retention, no read renewal, nonce binding, revocation/expiry/eviction refusal, actual pose projection and existing surface-quality kernel.
- `src/luggage_perception/luggage_perception/frozen_suction_service.py`, detector registration and three new typed message/service definitions: exact current-acquisition retention and original-frame measured-attachment checks.
- `src/luggage_planning/luggage_planning/joint_operation_actual_contact.py`: binding/geometry/identity/acquisition-pose/witness validation, late RPC ownership, at most one outstanding request across both clients.
- Two focused test files plus nearest sensor/frame docs and F26 pending inventory row.
- Proportionate discovered inventory repair: removed obsolete F24 source pointers from the cleaned workspace, retained the obligation as pending and pointed to extant ROS1 reference/current install declarations. Historical isolation receipt is explicitly no longer sufficient. Other shared inventory edits/formatting were not committed.

## Verification

- Exact sourced environment and commands: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-FROZEN-CONTACT/service_04/commands.sh`, `build_commands.sh`.
- `python3 -m pytest -q -x --tb=short src/luggage_perception/test/test_frozen_suction_service.py src/luggage_perception/test/test_frozen_suction_observation.py`: 60 passed in 0.62s; one deterministic execution each, AND functional gate, no reliability/latency claim.
- `python3 -m pytest -q --tb=short src/luggage_perception/test/test_directed_suction_quality.py src/luggage_perception/test/test_directed_suction_service.py src/luggage_perception/test/test_observed_contact_footprint.py src/luggage_perception/test/test_observed_suction_domain.py src/luggage_perception/test/test_suction_footprint_containment.py src/luggage_planning/test/test_joint_operation_contacts.py`: 194 passed, 2 opt-in isolated-ROS tests skipped, 1.12s; new frozen-service ROS gate ran separately.
- Isolated message build 23.8s and perception build 0.61s pass; planning install and four installed module/script hashes match source. Logs/probe under `../build_01/`.
- Actual ROS domain181: 26 requests and 26 responses (including late terminal response), 5 explicit corrupt-response injections; checksums pass, executor joined and context shut down. Synthetic measured-plane input only; no camera/Gazebo/actuator qualification.
- `python3 scripts/check_frame_contracts.py --mode baseline --output docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-FROZEN-CONTACT/frame_baseline_03`: all 50 cases pass, 24 interface migrations pending. `frame_baseline_01` preserves unsourced ROS import + stale F24 failure; sourced `frame_baseline_02` proves geometry pass but F24 missing source; after truthful inventory repair `frame_baseline_03` baseline passes. No migration-ready claim.
- Earlier component runs retained: unit_01 25 pass; service_01 33 pass, service_02 58 pass, service_03 60 pass; service_04 is final source/test snapshot including cross-client outstanding-RPC guard and complete frozen-buffer captures. Each run <128MiB and total <256MiB.

## Result

Pass at `5c0fdd9da1dacf297a35baaff0d599a513529d45` for this component only. Production preparation must still retain and bind this evidence to its issued plan, use it for directed queries across frame updates, and execution must consume it with confirmed actual attachment/seal and current native/source gates. ST-4 and the full objective remain active.

## Pointers

- `docs/agents/discuss/2026-11-11_1748_joint-operation-frozen-contact.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-FROZEN-CONTACT/service_04/summary.json`
