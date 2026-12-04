# 2026-11-10 -- Independent upper-layer placement offline G1

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: ULD-UPPER-LAYER-20261110
- subtask: OFFLINE-G1
- base_revision: c7039905cd9c186f27904a975ba93762ec5a49fe
- started_at: 2026-11-10T15:43:55+08:00
- completed_at: 2026-11-10T15:54:00+08:00

## Summary

User-authorized independent research line implemented in branch
`research/uld-upper-layer-g1`, worktree `/tmp/elfin_uld_upper_layer_g1`.
The fixed 864-case study found 168 conservative fixed-tool geometry
candidates, all with rear-offset contact. Six selected favorable cases had
all five stage IK poses solved. This is geometry/pose evidence only; no
connected whole-arm path or physical execution was validated.

## Requirement

- Frozen plan `45a50252`, OFFLINE-G1, includes the exact matrix, thresholds,
  stage boundaries, expected artifacts and minimum-sample rules.
- Upward carry, support handoff, withdrawal and rear pushing are independent
  of the existing downward gates/atlas and Gazebo attach shortcuts.
- Task acceptance is reproducible classification, not forced action success.

## Changed

- `research/uld_upper_layer/{assets,geometry,action,run}.py` in isolated branch:
  source asset expansion, conservative per-body boxes, explicit contact-mode
  targets, 864-case generator, bounded IK, evidence and stage diagrams.
- `research/uld_upper_layer/tests/test_action.py`: ten behavioral tests.
- `research/uld_upper_layer/{README,RESULTS}.md`: operation, results and limits.
- No production source/config changed. No simulator or live robot started.

## Verification

- `python3 -m unittest discover -s research/uld_upper_layer/tests -v`: 10 pass.
  Prior fixture-name failure preserved in development evidence before fixing.
- `source /opt/ros/humble/setup.bash && python3 research/uld_upper_layer/run.py --repo . --output /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_upper_layer_feasibility/g1_20261110_01`: completed in ~31 s at clean code commit `5bc9f85`.
- All 864 cases classified: 168 candidates, 612 empty handoff windows, 84
  aperture-clearance rejects. Case records, geometry, URDF, hashes, per-seed
  IK traces and PNG/SVG saved; capture_complete=true, ~1.7 MB artifacts.
- Six candidate selections followed the frozen largest-window rule. All had
  COM fraction 0.4 from leading edge, 3 cm ceiling gap, rear contact, yaw 90;
  all 30 stage poses had IK solutions. This is not central-COM IK coverage.
- Central-COM long-edge cases also have geometry windows: 55 cm box
  29.5–35 cm insertion; 70 cm box 37–50 cm; 80 cm box 42–60 cm, under the
  stated 3 cm gap, opening-aligned support, rear contact and yaw 90 settings.
- `git diff --check` in isolated worktree: pass.
- Primary `git diff --check` reports three existing blank lines at EOF:
  `docs/agents/discuss/2026-10-29_1917_occ-apply-evaluation-g1.md:50`,
  `docs/agents/discuss/2026-10-30_1426_occ-grid-acceptance-g5.md:58`, and
  `docs/agents/discuss/2026-11-02_0702_occ-freespace-final-claude.md:62`.
  These unrelated shared edits were preserved; full output is in
  `g1_development/primary_diff_check.log` under the evidence topic.
- `scripts/check_agent_contract.sh` in primary: 146 pre-existing diagnostics;
  complete file-by-file/missing-field report at
  `docs/status/evidence/uld_upper_layer_feasibility/g1_development/agent_contract.log`.
  No diagnostic names the current task. Global contract compliance is not claimed.

## Result

- pass at `5aabe6c9cca21815ed6e6b6346cb652f23aff316` for the bounded G1 task.
- Experiment code revision: `5bc9f85`; plan revision: `45a50252`.
- Fixed-tool candidates support continuing this action line. Entire arm
  collisions, withdrawal-to-push rotation/path, outside inversion, contact
  physics, real COM, grip peeling, force control and perception remain
  not_evaluated. No production fallback integration is claimed.

## Pointers

- `docs/agents/discuss/2026-11-10_1543_uld-upper-layer-offline-g1.md`
- `/tmp/elfin_uld_upper_layer_g1/docs/plans/2026-11-10_uld-upper-layer-g1.md`
- `/tmp/elfin_uld_upper_layer_g1/research/uld_upper_layer/RESULTS.md`
- `docs/status/evidence/uld_upper_layer_feasibility/g1_20261110_01/summary.json`
- `docs/status/evidence/uld_upper_layer_feasibility/g1_20261110_01/stages.png`
- `docs/status/evidence/uld_upper_layer_feasibility/g1_development/agent_contract.log`
- `docs/status/evidence/uld_upper_layer_feasibility/g1_development/agent_contract_final.log`
- `docs/status/evidence/uld_upper_layer_feasibility/g1_development/primary_diff_check.log`
