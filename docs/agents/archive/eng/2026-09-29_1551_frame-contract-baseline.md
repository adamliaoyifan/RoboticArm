# 2026-09-29 -- Frame contract baseline implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: FRAME-CONTRACT-20260929
- subtask: BASELINE
- base_revision: c07fe95c6fb26c09ef339ee4ebe6f5e574a8048f
- started_at: 2026-09-29T15:26:17+08:00
- completed_at: 2026-09-29T15:51:45+08:00

## Summary

Delivered 24-boundary inventory, ROS-free strict validators/full pose transforms,
50 fixed offline oracle cases and a migration-readiness gate. Runtime adoption
is explicitly pending for all 24 interfaces. Existing ROS messages, live node
behavior and other agents' dirty code were preserved.

## Requirement

User requested the interface inventory, strict checks and offline comparison
cases from the reviewed frame-unification proposal. Implemented the bounded
baseline in `docs/plans/frame_contract_baseline.md`, plan commit
`4cd91a6a52cd032842b3827ad067bdc819885f49`; no runtime migration authorized or
claimed by this baseline result. No simulation/hardware execution performed.

## Changed

- `docs/architecture/frame_contracts.md`: staged contract, semantics, use and limitations.
- `docs/architecture/frame_interfaces.json`: F01–F24 producers/consumers, current/target contracts, source and case pointers.
- `docs/architecture/README.md`: index entry.
- `src/luggage_description/luggage_description/frame_contracts.py`: strict pose/surface/atlas checks and tilt gate.
- `src/luggage_description/luggage_description/frame_transforms.py`: non-mutating SE(3), vector rotation and off-center box-to-tool conversion.
- `scripts/check_frame_contracts.py`: oracle checker, durable evidence and migration gate; row deletion or stale/offline evidence cannot clear it.
- `src/luggage_description/test/data/frame_contract_cases.json`: 50 analytic positive/negative cases.
- `src/luggage_description/test/test_frame_contracts.py`: 15 behavioral tests of cases, malformed data, readiness and evidence retention.

## Verification

- `source /opt/ros/humble/setup.bash && python3 scripts/check_frame_contracts.py --mode baseline --output docs/status/evidence/frame_contracts/baseline-final`: exit 0; 50/50 pass.
- `source /opt/ros/humble/setup.bash && python3 scripts/check_frame_contracts.py --mode migration --output docs/status/evidence/frame_contracts/migration-final`: expected exit 2; 24 pending interfaces; runtime not evaluated.
- After sourcing Humble: `PYTHONPATH=src/luggage_description:$PYTHONPATH python3 -m unittest discover -s src/luggage_description/test -p test_frame_contracts.py -v`: 15/15 pass.
- `git diff --check`: pass.
- `scripts/check_agent_contract.sh`: 11 pre-existing issues in 5 unrelated documents; exact files and fields are enumerated in the evidence summary. Global agent-document compliance is not claimed.
- Initial original-helper case failed on missing `ament_index_python` in the unsourced shell; complete evidence retained in `baseline/`. Sourcing the installed Humble environment resolved the dependency, without deleting or weakening the case.

Tests ran at plan HEAD plus a 96-path dirty tree. Exact source hashes and revision
are recorded in the final manifests. The code files committed below are the
tested files; unrelated dirty state is not part of this implementation commit.

## Result

Pass for baseline deliverables at `89b7a0032b84844522d38bbb419693a5705f415a`.
Production migration remains incomplete by design; new checks are not yet
installed on live boundaries. Do not interpret the offline pass as IK, controller,
message-roundtrip, hardware or end-to-end certification.

## Pointers

- `docs/agents/discuss/2026-09-29_1525_frame-contract-baseline.md`
- `docs/plans/frame_contract_baseline.md`
- `docs/status/evidence/frame_contracts/summary.md`
- `docs/status/evidence/frame_contracts/baseline-final/manifest.json`
- `docs/status/evidence/frame_contracts/migration-final/summary.json`
