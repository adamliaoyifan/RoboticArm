# 2026-11-19 -- Owned reference capture and verdict repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: LONG-RUN-CAPTURE-REPAIR
- base_revision: 3a49e1f28c2d6f64806d1917c4b540a7bcb26f8d
- started_at: 2026-11-19T02:07:06+08:00
- completed_at: 2026-11-19T02:23:16.041998+08:00

## Summary

Repaired the missed reference-collector lifetime and parent completeness boundary. GEN5 three-box scoped3/3 remains valid; mixed run was proactively stopped, not a physical capacity failure.

## Requirement

Implement `docs/plans/REFERENCE_CAPTURE_REPAIR_20261119.md` at0da9beb8. Preserve product policies/old evidence, qualify actual recorder/audit consumers and reissue a read-only generation after engineering closure.

## Changed

- `scripts/production/physics_reference.py`, `reference_capture_audit.py`, `simulation.py`: workload lifetime, per-phase allowance, durable raw identities, readiness/liveness/final coverage and query ownership.
- Focused actual CLI/process controls and nearest simulation documentation; existing regression-closure skill prevention,7-owner fanout audit.

## Verification

- `scripts/production/run.sh python3 scripts/production/test_source.py` with exact34-file matrix/argv in `reference_repair/offline/execution02.json`:587/587 identities,0 bad elements,153 subtests, scripts unchanged.
- `python3 scripts/validation/gate_controls.py --config reference_repair/audit_controls02.json --output reference_repair/audit_controls03`:9/9 expected cases. Exact workspace-relative evidence prefix is in Pointers.
- `scripts/production/build.sh --evidence docs/status/evidence/final_qualification/20261119/reference_repair/build02`:15 packages pass; install02:273/273. Native source bytes unchanged; evaluator must still bind installed dependency identities.
- Existing skill quick validation: pass. Actual synthetic native stdout and controlled clock are labelled; no new Gazebo/product run in this engineering scope.

## Result

- pass at `20bd6759` within collector/verdict scope. Full product/capacity awaits fresh GEN6; frame27 debt retained.

## Pointers

- `docs/agents/discuss/2026-11-19_0206_long-run-reference-capture-repair.md`
- `docs/status/evidence/final_qualification/20261119/reference_repair/REPORT.md`
