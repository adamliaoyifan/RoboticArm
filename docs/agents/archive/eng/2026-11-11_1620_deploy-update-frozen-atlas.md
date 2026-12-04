# 2026-11-11 -- Frozen deploy-update atlas resampling and qualification

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-0
- base_revision: 0ae1f8fb
- started_at: 2026-11-11T10:36:13+08:00

## Summary

After user confirmed cleanup complete, froze 34 exact scene/model/mesh/config
inputs, newly sampled the deploy-update empty-load atlas and independently
qualified all stored seeds. Updated source assets and byte-bound qualification
receipt. Whole operation and production execution acceptance remain open.

## Requirement

Historical atlas is not valid merely because scene hashes match. Current source
geometry/model and actual native collision world must be verified; no guessed
box size, borrowed simulation model or hardware motion during base sampling.

## Changed

Fresh isolated description install avoids the stale workspace install scene.
RSP and MoveIt actual URDF bytes match the frozen model, and actual SRDF matches;
captured complete container/pedestal native PlanningScene before sampling.
Resampled with existing 0.15m, four directed yaw bins, three branches, empty load,
0.30m transit clearance, serial wavefront and 0.10rad interpolation policy.
Source NPZ is byte-identical to historical NPZ because deterministic recomputation
reproduced it; this is fresh sampling plus independent validation, not relabeling
an old file. YAML records this run and exact fresh model capture is restored.

Audit exposed AGENTS' 1.5m base-to-container entry versus current source 1.059m.
User explicitly selected current source; updated only that stale AGENTS passage,
including world/base distinction. Height contracts remain unchanged. Shared
cleanup accidentally blacklisted current deployment filename: restored original
simulation-name blacklist, checked deployment accepts and both legacy sim names
refuse. Other pending cleanup changes are preserved, not staged by this task.

## Verification

Sampling 296.18s, 5600 cells: 2486 reachable, 95 marginal, 1199 unreachable,
1820 unknown. No improvement claim; distribution matches historical summary.
All 12,098 stored states passed independent FK: max 0.000495365m and
0.000208089rad, zero breaches against <=0.002m / <=0.02rad. Then all 12,098
states independently passed native bounds/collision validation in the original
frozen static scene using exact model SHA. Full original requests/responses
retained. Contact witnesses in directed yaw order: 1321/1569/1644/1515.
The actual artifact reader admitted the reviewed receipt and actual paired
replay refined both original seeds and produced a native checked 33-state
connection. Replay is empty-load/static-world only, no invented confirmed OCC or
measured box, and does not qualify a carrying operation.

Each state/artifact gate is a deterministic AND, not a statistical success-rate
claim. Original fixed inputs unchanged at run end. Evidence 57MiB, below 256MiB.
Sampling stack and three later native backend processes all cleanly stopped;
all native exit codes zero. No Gazebo, controllers, vacuum or hardware execution.

## Result

Qualified prior source assets ready for explicit complete-operation prepare
parameters. Receipt ties exact files, scene revision and full URDF+SRDF SHA.
Actual carrying refinement/connection/whole-chain certification remain mandatory.
No trajectory reuse/performance/capacity claim and no ST-3/ST-4 completion claim.
ST-0 broad baseline remains open pending remaining complete-operation evidence.

## Pointers

- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/deploy_freeze_01/manifest.json
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/deploy_freeze_01/native_qualification/result.json
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-0/deploy_freeze_01/pair_replay/result.json
- src/luggage_planning/data/reachability_atlas_deploy_update/README.md
- docs/agents/discuss/2026-11-11_1035_moveit-joint-st0-baseline.md

Commits: `0ae1f8fb` (native atlas consumer), `4694b206` (qualified source assets/geometry contract). Fresh isolated CMake install and installed loader passed with ordered local_setup. First inspection used aggregate description setup, which reintroduced old workspace planning prefix; missing receipt refused. No product sample consumed.
