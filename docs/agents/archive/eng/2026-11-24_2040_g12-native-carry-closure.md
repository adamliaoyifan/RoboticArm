# 2026-11-24 -- G12 native timing and carry comparison closure

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G12-ATLAS-BINDING
- base_revision: 53fb365acb2720e5373fa283f450aa8a3e516f36
- started_at: 2026-11-24T20:19:36+08:00
- completed_at: 2026-11-24T20:39:39+08:00

## Summary

Generation2 finishes the qualified finite O4 comparison after preserving gen1's failed cold positive. Added diagnostic phase timings only. The warm same-scene positive and two negatives pass; online384 and atlas576 both finish NO_VALID_IK with recorded collisions, no connection. O2/O3 repair holds; O5 live remains closed pending carry-target repair/review. No product pass claimed.

## Requirement

Execute `af5823539de1466fa85a9d9e863e339c948a4ab8`: native diagnostic fields, current affected controls, fixed cold/warm and negative controls, then each carry branch/mode once within the remaining original caps. Preserve budget, safety and all historical verdicts.

## Changed

- `src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp`: bounded six-phase timings and last entered stage in existing diagnostics_json; IK/collision/completion logic unchanged.
- `src/luggage_planning/test/test_joint_operation_atlas_native.py`: native positive asserts finite, nonnegative, bounded stage costs.
- Saved frozen native procedure, input producer, source/installed provenance, exact pairs, mode/branch call index, finite comparison, FK and box-subset diagnostics.

## Verification

- `scripts/production/build.py --evidence <base>/build01`: 15 packages, exit0, zero concurrent source changes; product `9281eb37c0e8f174335b98dd421f5f85bd30dbeb`.
- Isolated `scripts/production/run.sh python3 .../check_install.py --output <base>/install01.json`: 296/296.
- Installed `run_installed_controls.py src/luggage_planning/test/test_joint_operation_atlas_native.py`: 26/26, zero source product imports.
- Saved `freeze_replay.py` and committed `run_carry_replay.py --execute-frozen`: one fixed run, four controls and 960 comparison RPCs; no hidden retries.
- Cold0.328s (scene0.323s), warm positive0.033s (scene0.027s), named limit/collision negatives correct. Both eight-branch arms complete with NO_VALID_IK, not deadline.
- Including prior generation: 965/1024 IK, 0/32 connection, 98.877/300s, 216,985,292B/256MiB native artifacts; owned children exit0.
- `index_native_calls.py`: 964 exact raw request/response digest pairs and unique mode/branch/request identities.
- `audit_plane_payload.py`: existing SAT plus four analytic controls; 112/192 targets have strict payload/voxel overlap witnesses, remaining80 only clear for that subset. No geometry/unknown policy change or global infeasibility inference.
- Failed inline freeze type assertion, metadata helper invocation and first FK analysis API use explicitly preserved/disclosed. No scored run or Gazebo.

## Result

Pass for generation2's diagnostic/finite-comparison scope at `9281eb37c0e8f174335b98dd421f5f85bd30dbeb`. Product remains not_evaluated in this engineering generation; historical g2 FAIL unchanged. New live release is not issued. Current evidence supports reviewing collision-aware aperture target generation, not increasing branches or reducing safety margins.

## Pointers

- `docs/agents/discuss/2026-11-24_1932_g12-atlas-binding-repair.md`
- `docs/status/evidence/g12_atlas_native_timing/20261124/PLAN.md`
- `docs/status/evidence/g12_atlas_native_timing/20261124/REPORT.md`
- `docs/status/evidence/g12_atlas_native_timing/20261124/comparison_summary.json`
- `docs/status/evidence/g12_atlas_native_timing/20261124/native_call_index.jsonl`
- `docs/status/evidence/g12_atlas_binding_repair/20261124/REPORT.md`
