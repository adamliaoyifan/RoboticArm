# 2026-11-11 -- Dense aligned upper-layer simulation fixture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: ULD-UPPER-LAYER-20261110
- subtask: ALIGNED-SCENE-G1
- base_revision: f0b46209
- started_at: 2026-11-11T17:26:28+08:00
- completed_at: 2026-11-11T17:40:27+08:00

## Summary

Built the user-requested ceiling-constrained aligned-box fixture in the existing
research worktree. No upper-layer placement controller or automatic pick/place
execution was added. Final gravity and complete-stack startup measurements passed.

## Requirement

Use 24 independently dynamic boxes in four aligned layers, fill at least 90%
of canonical lower usable volume, retain a 0.28 m upper region for the 0.25 m
carryon, and exclude the normal downward-panel envelope. Preserve the user's
single-plan/no-evidence worktree cleanup; all run artifacts are in the primary
workspace. G1/G2 scope revisions and every failed rehearsal remain preserved.

## Changed

- `research/uld_upper_layer/scene.py`: source-derived hull, masses, actual ULD
  mesh and fixture generator. Exact box/triangle SAT rejects initial mesh
  intersections, including ribs and jambs omitted by semantic hull bounds.
- `research/uld_upper_layer/check_scene.py`: bounded gravity check, complete
  pose capture, source snapshot/hashes and owned-process-group teardown.
- `research/uld_upper_layer/launch_scene.sh` and README: isolated overlay and
  interactive scene-only launch with no simultaneous stack and Ctrl+C cleanup.
- `research/uld_upper_layer/tests/test_scene.py`: fixture, actual-mesh rejection,
  dynamic-body and transient-motion measurement tests.
- `src/luggage_gazebo/launch/sim_world.launch.py`: optional world_sdf input;
  existing default world remains unchanged.
- Single V1 plan section 10 records successive measured scene generations;
  earlier claimed generations are superseded, not rewritten.

## Verification

- `python3 -m unittest discover -s research/uld_upper_layer/tests -v`: 17 pass.
- `ign sdf -k /tmp/uld_upper_layer_scene_v1_aligned/standalone.sdf`: Valid.
- `bash -n research/uld_upper_layer/launch_scene.sh`: pass.
- `git diff --check` in worktree: pass.
- Final gravity case `settling_07`: 5.000 s captured, 24 boxes observed,
  maximum horizontal change 0.0000003023 m, vertical change 0.0042467430 m,
  angle 0.0000003948 rad; passes unchanged 0.003 m / 0.010 m / 0.01 rad gates.
- Final fill fraction 0.906886, support Z=1.73 m, upper headroom 0.28 m,
  test payload 0.55 x 0.40 x 0.25 m; source panel depth 0.286 m and full
  fixed-tool depth 0.326 m exceed the 0.03 m remaining above the payload.
- Tested source hashes match committed f0b46209 exactly; test run revision and
  unrelated dirty documentation removals are preserved in the manifest and
  final_revision_binding.json. No second live stack was launched.

Repository-wide `scripts/check_agent_contract.sh` returns 157 historical or
unrelated diagnostics, none for this task's threads/note. Every file and missing
field is listed in `development/agent_contract.log` under the evidence root.
The 11 diagnostics added since yesterday are other agents' 2026-11-11 notes
missing completed_at; no such note was modified here. Primary `git diff --check`
retains the three prior EOF blank-line failures:
`docs/agents/discuss/2026-10-29_1917_occ-apply-evaluation-g1.md:50`,
`docs/agents/discuss/2026-10-30_1426_occ-grid-acceptance-g5.md:58`,
`docs/agents/discuss/2026-11-02_0702_occ-freespace-final-claude.md:62`.
No repository-wide contract compliance is claimed.

## Result

Pass at `badb77ac7d25ec27e71a25af17b41af4f8a0d572` (final code `f0b46209`; the final commit adds only the exact replay pointer).
S20, both controllers and MoveIt were ready; 24 lower models were observed.
Direct discovery found exactly one clock publisher and the independent probe
received monotonically advancing clock samples. Both stacks were stopped.
All startup probe failures remain recorded, including wrong controller/name
matching, stale CLI snapshot and custom-context/QoS incompatibilities; those
were measurement-script failures, not product startup repairs. The fixture uses synthetic rigid boxes
and an explicitly declared planar contact at the canonical ULD floor Z=0.53 m;
the original ULD mesh is retained. This proves setup stability only, not support
immobility during pushing, full-arm continuous paths or upper placement success.
Scene-only launch does not feed fixture truth into online mapping or MoveIt.

## Pointers

- `/tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md`
- `docs/agents/discuss/2026-11-11_1725_uld-upper-layer-aligned-scene-g3.md`
- `docs/status/evidence/uld_upper_layer_scene/g1_20261111/settling_07/summary.json`
- `docs/status/evidence/uld_upper_layer_scene/g1_20261111/final_revision_binding.json`
- `docs/status/evidence/uld_upper_layer_scene/g1_20261111/scene_preview.png`

- `docs/status/evidence/uld_upper_layer_scene/g1_20261111/stack_startup_05/summary.json`
- `docs/status/evidence/uld_upper_layer_scene/g1_20261111/development/agent_contract.log`
