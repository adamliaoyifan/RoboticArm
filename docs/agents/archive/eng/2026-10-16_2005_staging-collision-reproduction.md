# 2026-10-16 -- Carrying staging collision reproduction

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Prior goal turn clarified design but did not advance functional acceptance. Resumed existing CORE claim in isolated worktree. Confirmed earlier IK generation and checker build terminal, then ran native endpoint check without services or motion. Commit 04b8934b permits an explicitly named attached payload in the offline checker; unloaded mode retains its rejection rule. Build and diff checks pass.

Both recorded staging configurations reproduce payload/link1 and payload/link2 contacts in the reconstructed scene. Across 29 rows (two recorded plus nine offset targets times three seeds), 23 solved states were checked and 11 endpoints are within bounds and collision-free. Same target may have clear and colliding IK branches. Box placement target and actual grasp remain fixed. This supports bounded staging geometry/IK alternatives as next action; does not certify connecting trajectories or justify changing a safety margin. Scene is reconstructed from saved prior scene plus measured attachment, not an exact serialized submission scene. No simulation, service or physical execution launched.

Next: integrate bounded staging candidate generation into route search with existing deadline and full edge certification, then rerun complete measured pick/place/release/OCC chain. F1-F3 and paired performance remain unverified; goal remains active.

## Pointers

- `docs/status/evidence/placement_prior/g1/staging_probe01/result.json`
- `docs/status/evidence/placement_prior/g1/staging_probe01/native.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/observation_check.cpp`
