# 2026-11-21 -- G9 view goal and observed provenance acceptance EVAL g9

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: c91cef3b5238ae5052116fd3e163282c741eb622
- generation: 9
- plan_revision: 20845a6b8e6b9fa319e3da7f8e82e0931c71a282
- started_at: 2026-11-21T11:21:37+08:00
- completed_at: 2026-11-21T12:00:00+08:00

## Summary

Read-only g9. CP0 7504/7504, CP1 306+286, CP2 STARTUP_READY. Both G9
repairs live-verified: observe_uld_aperture_aim passed 10.3s (g8: TIMED_OUT)
via bounded equivalent-angle selection; observation qualification passed
under map content updates. The campaign reached the FURTHEST boundary of the
observed-only effort and recorded three firsts: official lidar_evidence
PASS (complete=true, zero reasons; 487 livox + 610 optical INTEGRATED
receipts; epoch1/rev36/observed484 map bound), run-level capture_complete
true with missing=[], and timing coverage complete. Map census at prepare:
437,211 free cells, fully-free columns 3,121 (g6 rgbd-only: 1,956 — LiDAR
fusion measurably increased proven-free space). coverage1 refused at prepare
after 138.0s bounded search: 16 candidate local checks — 15 DEADLINE + 1
NO_PLACE. Decisive measurement: every check carries 5,384 scene objects
(conservative voxel columns) against the 2.0s native budget, elapsed 2.01s =
ceiling on every DEADLINE — structural budget-vs-scene-size, not marginal
planning; g6's identical stop was the same mechanism at smaller scale.
original3 not_evaluated (zero boxes, no sample). 4.5GiB preserved; 0
residuals; 7504 pre+post zero drift; no retry/edits.

## Requirement

Q-20261121-1 per docs/plans/G9_VIEW_GOAL_ACCEPTANCE_20261121.md.

## Pointers

- docs/status/evidence/g9_view_repair/20261120/claude_eval/REPORT.md
- Thread: docs/agents/discuss/2026-11-21_0011_g9-view-provenance-claude.md

## Pitfalls hit

- DEADLINE verdicts at exactly budget (2.01s vs 2.0s) with a 5,384-object
  scene mean the checker never finished: read scene size from the archived
  request CDR before attributing to planner randomness.
- One completed NO_PLACE among 15 DEADLINEs proves the checker CAN finish
  (early-exit branch search), isolating construction cost as the structural
  term.
