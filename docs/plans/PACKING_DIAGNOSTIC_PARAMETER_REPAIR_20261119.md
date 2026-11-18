# Recorded-parameter repair for offline packing diagnosis

Parent POST-REFACTOR-ACCEPTANCE-20261118; proposed engineering subtask PACKING-DIAGNOSTIC-PARAMETERS generation1, owner eng/codex/gpt-6. This is supporting analysis tooling only. Start its runnable claim only after GEN6's terminal Result, artifact drift audit and explicit freeze release. Do not alter active frozen artifacts. User authorized the implementation/verification sequence; no additional approval is required for this scoped repair.

## Proven defect and bounds

The official `scripts/production/packing_diagnosis/replay.py` assigns .05m horizontal/vertical margins, while the actual original20261117, GEN5 and GEN6 launch receipts record .02m/0m. The old official diagnostic fails deterministic third-box ordering on GEN5. An independently identified offline copy consuming the recorded policy reproduces all3 candidate prefixes on GEN5 and GEN6. Original20261117 raw inputs also reproduce all3 prefixes with2187 newly recovered exact build-receipt source files; its original runtime archive remains absent and must not be silently replaced.

The renderer additionally labels every epoch as2, always says.05m extra clearance and always labels unassigned driver time3.782s. These are stale analysis assumptions, not production-motion defects. Do not change product geometry, packing rank, motion, release gap, support thresholds, sensor joins or original verdicts.

## Implementation

1. Read required actual runtime collision policy once at the CLI boundary. Require finite nonnegative real numeric XY/Z values, excluding bool, NaN/infinity, missing/empty/malformed input. Return structured `not_evaluated` with an exact reason and nonzero exit when it cannot be established; never default to today's source or a remembered parameter.
2. Pass that policy explicitly to nominal pool ranking and selected-grasp envelope replay. Import release-gap constants from each run's verified archive and cross-check recorded admission values. Resolve the declared active scene from its frozen archive, retaining exact transform checks. Keep required replay-source/dependency bindings and observed prefix/cardinality checks. Do not invent unsupported route parameters.
3. Make figure epoch, obstacle clearance and unassigned-time annotations consume statistics from this very analysis. State predicted versus observed geometry and separate release height/uncertainty/obstacle margin. Preserve the existing static figure consumer instead of adding a second permanent judge.
4. Expose a machine-readable CLI outcome for the official analyze path. Successful deterministic analysis is `pass` with explicit diagnostic scope; missing source/effective policy/replay mismatch is never product failure or proof of capacity. Output/archive/result paths cannot overwrite raw run input. Do not overwrite historical diagnoses.
5. Retire the temporary evidence-only judge copy from future instructions; preserve its original files/hashes as historical evidence. Update nearest production documentation and existing `elfin-regression-closure` skill, linking this case and the effective controller-gain counterexample. Describe actual-consumed parameter provenance and process monitoring by exact owned identity; do not add a parallel general rule tree.

## Exact verification

No new scored/live product runs for this pure offline judge change. Reuse immutable GEN5/GEN6 raw three-box runs with separate judge identity; historical verdicts stay unchanged. Environment is the unchanged `scripts/production/run.sh` Humble install, no ROS nodes/Gazebo. Freeze input and judge file hashes before/after each command.

- Focused behavioral tests cover valid .02/0 and a different valid policy; missing file/object/field, negative/nonfinite/bool/nonnumeric values, wrong archived scene and mismatched release-gap inputs refuse with the expected named reason. Tests must exercise the actual CLI for preflight outcomes, not source-text matching.
- Through `scripts/validation/gate_controls.py`, execute the official diagnostic CLI once per control: healthy immutable GEN6 three-box yields exit0/pass and3 exact adopted-prefix/cardinality matches; each invalid policy yields nonzero/not_evaluated and its specific reason; original source archive absent yields nonzero/not_evaluated rather than current-source fallback. Healthy output must distinguish different runtime annotations. No statistical reliability claim; this finite matrix is an AND of distinct boundary controls, each required correct once.
- Run actual render from the qualified statistics, inspect one box overlay and the timing figure, and assert values through the render metadata seam rather than source strings.
- Proportionate affected tests plus byte/format checks; no product rebuild needed for scripts-only analysis changes. Keep all failed controls. Independent final hash audit must show unchanged product/source/install/workload/raw input identities.

## Outputs and closure

New evidence under `docs/status/evidence/final_qualification/20261119/diagnostic_repair/`: report, machine summary, original healthy/negative commands/stdout/stderr/exit, gate-controls result, fresh source bindings/statistics/figures and SHA inventory. Separate original run, recovered build source (if used), judge and renderer identities. Role note, scoped engineering commit and authoritative thread Result required. Final task report keeps27 global migration obligations and all unavailable historical timing facts explicit. Density improvements still require the previously agreed root-cause review; this repair only corrects the diagnosis.
