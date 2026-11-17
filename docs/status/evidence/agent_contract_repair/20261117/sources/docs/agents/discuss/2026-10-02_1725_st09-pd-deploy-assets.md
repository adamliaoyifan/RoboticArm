# 2026-10-02 -- ST09-PD deploy-profile assets

- status: done
- to_role: eng
- to_agent: claude-deploy
- to_model: glm-5.3
- kind: subtask
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-PD
- depends_on: none
- revision: ab9e91001cfdcaa561bf3a09923378597ea06050
- generation: 1
- plan_revision: ab9e91001cfdcaa561bf3a09923378597ea06050
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-02 17:25 -- codex/gpt-6

Use worktree /tmp/elfin-st09-deploy-assets and branch implementation/st09-deploy-assets at ab9e910. Implement the complete plan without Gazebo or hardware motion. Correct hardware defaults so empty arguments select installed scene_tf_deploy.yaml and atlas_runtime_deploy.yaml, never sim assets. Set strict identity enforcement. Produce a versioned manifest with measured hashes for scene, seven-face geometry, expanded hardware URDF, SRDF, tool link, ordered joints, four atlas payload variants and their directed graphs. Regenerate or migrate assets to concrete-tool v2 semantics and validate graph direction/connectivity. Add a fail-closed deploy site-pose schema; keep unmeasured poses valid false and current as the only safe fallback. Test source and fresh-install resolution, five independent one-byte identity mutations, graph integrity/routes, pose negatives, focused package suites and clean build. Evidence goes to docs/status/evidence/frame_migration/ST09-parallel-PD-REV/. Do not edit ST09-I route, certifier, executor or caller files. Deliver a clean commit and close with agent_complete.sh.

## Pointers

- `docs/plans/frame_migration_st09_deploy_assets.md`
- `docs/architecture/frame_contracts.md`
- `docs/architecture/container_geometry.md`

## Open

- Prepare strict deploy scene, atlas, graph, pose-schema and install assets in parallel with ST09-I.

## Claim -- eng/claude-deploy -- 2026-10-02 17:27 -- claude-code/glm-5.3

- started_at: 2026-10-02T17:27:39+08:00
- claimed_generation: 1
- claimed_plan_revision: ab9e91001cfdcaa561bf3a09923378597ea06050
- claimed_dependencies: none

## Result -- eng/claude-deploy -- 2026-10-02 18:31 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-10-02T18:31:04+08:00
- revision: 5794448288cee78b50ae0ba93ec1fa5d7f9b61cc
- tests: tests/st09_parallel/PD 44 passed (source + copied fresh install; 5 one-byte identity mutations, graph validation, pose negatives); luggage_planning 791 passed; luggage_description 200 passed; remaining failures are the ab9e910 baseline (frame_contracts x2, wrist j6 x1)
- summary: Strict deploy profile (empty args -> installed scene_tf_deploy.yaml + atlas_runtime_deploy.yaml strict; sim-named/missing/ambiguous/hash-mismatched assets are named rejections), versioned identity manifest, four regenerated v2 deploy atlases FK-certified via a no-Gazebo planning-scene stack, one directed route graph per atlas (8/8 targets chained), deploy site-pose schema with current as the only executable fallback. Site poses unmeasured = hardware-calibration prerequisite.
- evidence: docs/status/evidence/frame_migration/ST09-parallel-PD-ab9e910

