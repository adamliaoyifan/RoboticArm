# 2026-09-18 -- EVAL wave review and master landing

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done

## Summary

User-directed review-and-land of the worktree state. The uncommitted EVAL
wave (defects 7, 10-16) was reviewed file-by-file, one real defect was
fixed before committing (sidecar producer gate), and the wave landed on
master together with eng/cursor's two completed same-morning waves
(place stacking contract, real-scenario defect catalog). Satellite
worktrees surveyed: every other eng branch already merged; ST-3 5b414cb
left unmerged by user decision (deferred to the dynamic-suction
integration); cancelled PF-R7 branches never merge.

## Changed (master, local — not pushed)

- db5a563 perception(eval): replay index sidecar, CDR stamp fast path,
  minimal artifacts (+ producer gate added in review)
- 5abab24 planning(eval): isolated MoveIt cargo collision objects
- b479f13 perception(eval): site-pick TF interpolation, cargo scene
  wiring, pickup XY candidates
- e814576 packing: place stacking contract tests; real-scenario packing
  defect catalog (eng/cursor waves, role notes 1000/1140)
- docs(agents): audit-thread landing post + OPEN.md Q-20260916-3 update

## Review findings

Fixed: load_index had no producer gate — a site_pick sidecar
(lidar_stamps=[], camera_k_variants={}) served to replay_evaluate
--with-lidar without archive would silently drop all lidar stamps and K
variants, violating the "a bad sidecar can only cost time" invariant.

Recorded nits (not fixed, listed in the thread post): TF-edges upgrade
path leaves index.json tf_edges_file=None; minimal-artifacts rows carry
ply_vertices=0; npz frame-id %-escape not round-trip-safe for literal
%2F; backfill tf_mode reads cumulative buffer stats.

## Verification

ROS humble, source tree first on PYTHONPATH: luggage_perception 967
passed + 2 skipped (952 suite + 15 campaign), luggage_planning 388
passed, placement cluster 39 passed. git status clean except debug2026
(user's live D555/DDS notes — left untracked).

## Pointers

- docs/agents/discuss/2026-09-16_1228_dirty-tree-defect-audit.md
- docs/status/evidence/eval_wave_replay/2026-09-17_eval-wave/
