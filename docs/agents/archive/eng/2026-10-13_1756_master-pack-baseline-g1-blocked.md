# 2026-10-13 -- BASELINE G1 blocked at route search

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: MASTER-PACK-20261013
- subtask: BASELINE
- base_revision: b1de4cb9f9ea17e4b3aae277a4306574284ca812
- started_at: 2026-10-13T16:45:15+08:00
- completed_at: n/a

## Summary

Blocked. Corrected 2026-10-13 after review (codex/gpt-5). Progress: detection
blocker localized to the prompt override; measured authorization and geometric
candidate generation (828 geometric slots) work. Not met: B2 is partial
(zero-voxel rejection only), B3 is unmet (no production COLLISION/pass proof
for the same q and payload), B4 not reached, B5 not evaluated, B6 incomplete
(capture_complete=false, replay_possible=false, missing last_boundary). The
scored two-box run was not started. The rehearsal ran `corridor_planner=graph`
(source default; runner set no override), not the previously verified lattice.

## Requirement

- Acceptance remains B0-B6 in
  `docs/plans/master_pack_baseline_seed_chain_recovery.md` at
  `ecab808d7ca6b35ef86645fb602b83b9e0762b94`.
- A planning-stage failure stops the task. Atlas, seed-chain, TF, box
  type, safety gates, and control gains were not tuned.

## Changed

- Branch `agent/eng/master-pack-baseline-g1` at
  `e5d792b86384f5ab16f2a4348968f964f4a567ff`.
- Worktree `/tmp/elfin-master-pack-baseline-g1`.
- Driver QoS, `--frame-runtime`, first-failure stop, and exit code.
- Descriptive YOLO prompts left to the yaml. Bare override detects 0
  boxes on the saved frame; the yaml prompt detects one at 0.613.
- inch20 catalog, tiers, model, deploy_update scene, atlas, and poses.
- Zero-voxel placed boxes raise and do not advance map revision.
- Typed place now calls SelectPlacePathV2 and keeps the planner's
  slot request id.

## Verification

- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest --import-mode=importlib` on the new B0-B3 tests plus `test_cargo_map_commit_contract.py`, `test_suitcase_visual.py`, `test_occupancy_place_paths.py`, `test_legacy_locks.py`: pass (17 on the last focused run; 72 on the earlier combined run).
- Diagnostic frame SHA256 `e6c690250fc9316bf4dddf03fc38b505d4542e1a1a98de490076b1f428567805`. Bare prompts: 0 detections. Yaml prompts, twice: one cargo box, confidence 0.6134394407272339, bbox [228, 90, 449, 238], `repeat_match=true`.
- Rehearsal readiness: one `/clock` publisher, camera samples 110-121, inference samples 142-151, stamps increasing.
- Rehearsal box 1: authorization AUTHORIZE, ComputePlacementV2 `feasible=828` (geometric count, not routes), selector `PLANNING_BUDGET_EXHAUSTED` after 43 route-attempted candidates, 43 sampler-miss replans. Wall 82.9 s. Driver exit 1.
- Scored `max-boxes 2` run: not run. The rehearsal already failed in route search.
- Sim teardown after the rehearsal: `stop_sim: stack stopped`. No Gazebo process remained.

## Evidence close-out (read-only, no sim)

- Planner: `graph` (sim_world.launch.py:93, trajectory_selector_node.py:152). No runtime param dump captured; source-established only.
- Per-candidate: `rehearsal/candidate_failures.json`. 43 candidates (808..760), all `sampler_miss`. Every logged edge failure is PORTAL_TRANSIT from one seed q to 4 goal-q log groups (3-decimal rounding; not proof of strictly equal requests/scenes), MoveIt -27 GOAL_STATE_INVALID (OMPL "Invalid goal state"). Cause of invalid goals (collision vs bounds) not in the log; hypothesis only.
- Request boundary: not captured; case is `not_replayable`. `last_boundary` is published only by motion_planner_node, not the typed chain. Hook `ST09_PORTAL_CAPTURE_DIR` (moveit_edge_adapter._keep_portal_failure) exists and was unset. See `capture_gap.md`.
- Dirty tree: rehearsal head b1de4cb + 15 dirty status lines == e5d792b for 8 runtime-loaded files only (sha256 match; NOT a full run identity: meshes, textures, SDF/URDF, atlas data unverified; commit made 17:56:28 after run end 17:55:47). `commit_mapping.json`.
- Archived to the primary workspace evidence dir, 145 files, sha256 verified identical.
- No budget increase, no two-box scoring, no seed-chain dispatch. A live rerun or algorithm switch needs a new same-lineage scope.

## Result

- blocked. Gate status: B0 partly covered (call tests only), B1 partial, B2 partial, B3 unmet, B4 not reached, B5 not evaluated, B6 incomplete. Commit `e5d792b86384f5ab16f2a4348968f964f4a567ff` is the enablement, not a passing baseline.

## Pointers

- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/`
- `e5d792b86384f5ab16f2a4348968f964f4a567ff`

## Next scope (proposed, not started)

One bounded task: capture exact pre-call portal goal, scene, attachments, ACM; classify collision vs limits vs goal constraint. Verify the existing hook and a full SelectPlacePathV2 request capture separately. No rescan, lattice or seed-chain. G1 stays blocked; history stays not_replayable.
