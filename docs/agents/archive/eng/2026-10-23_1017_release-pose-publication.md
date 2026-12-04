# 2026-10-23 -- Gazebo release pose publication verification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Gazebo publisher and three real Pose_V messages verified at f1a5898d. Exact raw replay reproduces valid preloaded suitcase poses discarded by the unchanged release parser when zero-valued fields are absent. Runtime pickup-box publication at historical release remains unconfirmed: follow-up startup aborted before creation. No product fix, scored packing attempt, or arm motion. Both owned stacks stopped. Full startup failure and raw topic evidence preserved and hashed in primary and integration worktree.

## Pointers

- `docs/status/evidence/occ_owner_b1/release_pose_publication_20261023/REPORT.md`
- `docs/status/evidence/occ_owner_b1/release_pose_publication_20261023/raw_pose.txt`
- `docs/status/evidence/occ_owner_b1/release_pose_publication_20261023/parser_replay.json`
- `docs/agents/discuss/2026-10-22_2153_direct-portal-first.md`
