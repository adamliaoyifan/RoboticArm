# 2026-11-19 -- Frontier interior search opportunity

- role: eng
- agent: codex-frontier
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: FRONTIER
- base_revision: 3dc60711
- started_at: 2026-11-19T12:22:54+08:00
- completed_at: 2026-11-19T12:26:00+08:00

## Summary

Generation 2 repairs O3 search opportunity before integration. Exact bound
frontiers can touch the semantic hull while native collision still checks the
real STL scene. The original generator offered only hull/neighbor X boundaries;
original lattice candidates contributed transverse Y but no interior X.

## Requirement

Same O3 plan revision `7ae8f6a5`: preserve original pool continuation and actual
native opportunity. No safety, geometry or acceptance relaxation. Pair a boundary
with its nearest admitted strictly interior original candidate in the same
support height, directed heading and measured common depth region.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`: `pair_boundary_continuations` preserves original identity, deduplicates exact poses, shares stop/deadline callbacks, and reuses existing admission. Native-grid distance orders eligible original candidates; no extra physical margin is introduced.
- `src/luggage_planning/test/test_placement_frontier.py`: controlled native cap-two boundary failure/interior success, strict XY, same-slice and region selection, global dedup, alternate geometry, map invalidation, cancellation, nearest-unknown-volume rejection followed by the next admitted old target.

## Verification

- `PYTHONPATH=src/luggage_planning:src/luggage_packing:src/luggage_description:src/luggage_perception:src/luggage_common python3 -m pytest -q src/luggage_planning/test/test_placement_frontier.py src/luggage_packing/test/test_selected_pose_admission.py src/luggage_packing/test/test_selected_pose_diagnostics.py`: 57 passed in 0.30 s.
- Direct observation: resolution .02 synthetic fixture admits a .22/.14/.12 box with 8-degree uncertainty and release gap .04 at x=.35946123490734494, with zero release-envelope back-wall gap. Off-centre variants also reach zero gap.
- Source mechanism: semantic hull and native STL are separate; full scene collision and non-suction payload contact rejection remain unchanged.
- Native/FCL tangency failure and live improvement: not_evaluated. The cap-two test deliberately controls native rejection; it demonstrates scheduling opportunity only.

## Result

- pass at `2e45cc64` for O3 generation 2 module scope. Root integrates the helper into its target schedule.

## Pointers

- `docs/agents/discuss/2026-11-19_1222_packing-search-frontier-g2.md`
- `docs/status/evidence/packing_search_optimization/20261119/O3/g2/manifest.json`
- `docs/status/evidence/packing_search_optimization/20261119/O3/g2/pytest.txt`
