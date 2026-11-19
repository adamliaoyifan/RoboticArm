# 2026-11-19 -- EVIDENCE implementation

- role: eng
- agent: codex-evidence
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVIDENCE
- base_revision: 163db8e80743139ef8f464d86b43d9c3bcee7490
- started_at: 2026-11-19T12:04:15+08:00
- completed_at: 2026-11-19T12:12:40+08:00

## Summary

Exact bound admission replay now retains complete transforms, observed snapshots,
phase poses and margins. All 48 finite admission matrix cases replay with equal
decisions and reasons. Seven GEN8 requests are inventoried without reconstructing
missing historical branch transforms from current defaults.

## Requirement

- O1 at plan revision 7ae8f6a51619b4027149c0b85188592ef1fdf284: exact inputs,
  bounded content-addressed capture, separate candidate/branch ledgers, replay
  parity and missing-transform/wrong-map/double-rotation/phase negative controls.
- Historical absent inputs explicitly not_evaluated; no simulation.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation/placement_admission.py`
- `src/luggage_planning/luggage_planning/joint_operation/admission_replay.py`
- `src/luggage_planning/test/test_admission_replay.py`
- `scripts/production/replay_placement_admission.py`
- `scripts/production/inventory_gen8_admission.py`

## Verification

- Exact production-environment/source-overlay pytest argv in evidence manifest:
  `test_admission_replay.py test_bound_placement_geometry.py`: 76 passed,
  zero failed/error/skip; 57 new cases and 19 existing geometry cases.
- Official replay CLI: healthy pass, missing transform not_evaluated, wrong map,
  double rotation and release/settled mixup fail; all result files retained.
- `scripts/production/run.sh /usr/bin/python3 scripts/production/inventory_gen8_admission.py --integration docs/status/evidence/final_qualification/20261119/root_g8_analysis/integration.json --output docs/status/evidence/packing_search_optimization/20261119/O1/gen8_inventory.json`:
  seven exact requests (3/1/3), 397 admission branches, zero complete historical
  full-admission comparisons. Retained raw quality requests support narrower work.
- Initial serializer failure retained before repair; final owner digest parity
  restored by preserving frozen envelope tuple fields.

## Result

- pass at `05ac582a2a0e7e9056265c343764e746f843b122` for O1 finite capture/replay contract.
- Full historical GEN8 admission/preparation numeric replay: not_evaluated because
  rejected branch R_bc and effective predicate inputs were not captured.
- Integration wiring/build/live certification remain root-owned; no live result
  or population reliability improvement is claimed.

## Pointers

- `docs/plans/PACKING_SEARCH_OPTIMIZATION_20261119.md`
- `docs/agents/discuss/2026-11-19_1203_packing-search-evidence.md`
- `docs/status/evidence/packing_search_optimization/20261119/O1/README.md`
- `docs/status/evidence/packing_search_optimization/20261119/O1/manifest.json`
