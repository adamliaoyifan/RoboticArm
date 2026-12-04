# 2026-11-20 -- g4 execution refusal and capture-boundary review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Retain g4 BLOCKED/product FAIL0/3 and mixed not_evaluated. Read-only audit
corrects the suspected preparation-continuation explanation: actual native
dispatch covers floor regions0/1/2 (four bindings,three poses,four branches),
with a certified incumbent and IMPROVEMENT_LIMIT. This demonstrates the scoped
search coverage repair on box1, not whole-chain qualification or general success.

Six execution suffix revalidations pass (index0 twice,index1,index2 twice,index3),
all at map_revision13. The first refusal is index4 before place_release is sent,
at map_revision321. Settled-box admission remains accepted, including with actual
attachment geometry. The native suffix response rejects the FUTURE place_retreat
leg: sample181/246, camera_link versus placement-prior-occ-voxel-2, depths
0.0005834469 and0.0006087597m. It is a predicted collision in the current model,
not observed physical contact or evidence that release occurred. The strict
motion outcome says submitted=false; the runtime still may hold a payload.

The broad BOUND_NATIVE_ADMISSION_REQUIRED wrapper and empty suffix on
NATIVE_CERTIFICATION_REFUSED do not identify the collision, but the preserved
refusal_summary.json does. A pose/attachment/certificate continuation mismatch
has not been demonstrated. Map revision/content changed before the refusal;
whether those cells represent real environment, self-observation or a map/scene
conversion defect remains unproven. Do not relax collision thresholds or bypass
revalidation on the basis of a sub-millimetre reported penetration.

The carry execute-leg interval (index3 entry to index4 entry) is285.624s wall.
This includes that stage's validation/motion/waits; motion-only duration is not
established by the stage timestamps alone. Prepare59.22s, execute353.11s.

## Confirmed capture-contract defect

operation_cycle.run_observed_cycle calls stage('execute', execute_prepared), which
returns an action result normally. driver.stage marks that callable pass. Only
after leaving the stage (and optional pre-pick recovery) does operation_cycle
raise for result.success=false. The archived driver stages therefore contain no
refused entry despite terminal execution_failed. FailureWindow.poll and
audit_window select only refused stages; poll never triggers pre/post snapshots
and the audit returns T2_FAILURE_STAGE_MISSING. A514MiB bag does not by itself
prove the required window. Preserve this capture verdict; do not rewrite old rows.

## Next engineering order

1. Reproduce the semantic-result/stage bookkeeping defect through the real
   cycle/collector boundary. Record returned execution failure inside its stage
   while preserving authorized pre-pick recovery; never retry while carrying.
   Qualify healthy, execution-failed and recoverable-prepick controls and the
   official capture audit. Retain all old verdicts.
2. Replay preserved index3/index4 ValidateRoute requests and responses offline
   with their exact model/scene/attachment. Compare changed occupancy objects,
   original trajectory and collision sample. Then trace implicated voxels to
   measured integration/self-filter inputs. Missing source samples stay unknown.
3. Repair only the demonstrated map/scene/path consumer defect, if any. If the
   new obstacle is real, assess explicit held-payload recovery separately;
   re-preparing from a pickup-state assumption is unsafe and is not authorized
   by the original search repair.
4. Propagate the structured native refusal to terminal diagnostics and capture
   while retaining current safety gates. Only after evidence and behavioral
   controls are complete, rebuild/freeze and issue a new scored generation.

No product/test/config/install changes, no live restart, no native replay in
this review. Execution task closure and product/capture failures remain separate.
The global agent-contract check reports an existing formatting defect in the new
Claude note `docs/agents/test/2026-11-20_0950_packing-native-coverage-claude-g4.md`:
missing `## Pointers`. This review does not rewrite that evaluator-owned note.

## Pointers

- `docs/status/evidence/packing_native_coverage_repair/20261120/g4_review/summary.json`
- `docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/claude_eval/original3/runtime/execution/5751135176894215_2be0bfeb63e48758/01128_refusal_summary.json.gz`
- `src/luggage_gazebo/luggage_gazebo/operation_cycle.py`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
- `scripts/production/failure_window.py`
- `src/luggage_planning/luggage_planning/joint_operation/revalidation.py`
- `docs/agents/discuss/2026-11-19_2235_packing-native-coverage-claude-g4.md`
