# 2026-11-21 -- G10 local check voxel merge acceptance EVAL g10

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: 825cc8fb084d894d113c5e13028c0895206e36f9
- generation: 10
- plan_revision: a0d5d73d8e6569b1850a65e0b1873af5c6824412
- started_at: 2026-11-21T12:08:42+08:00
- completed_at: 2026-11-21T13:00:00+08:00

## Summary

Read-only g10. CP0 7513/7513, CP1 563+286, CP2 STARTUP_READY. The G10
repair is live-verified: local checks now complete (4 LOCAL_PATHS_VALID + 2
NO_PLACE + 1 DEADLINE vs g9's 15 DEADLINE), scene 3,314 objects, and for
the first time in the observed-only campaign four candidates carry
certified local place branches (52/52-point outgoing). Capture gates all
green (window PASS, lidar_evidence PASS complete=true, run capture
complete). coverage1 still refused at prepare (228.5s bounded): the stop
moved one stage deeper to route assembly — 43 connection calls = 17
CHECKED_GEOMETRIC_CONNECTION + 26 DEADLINE under a prorated ~0.74s budget
(max_edge_s=2 minus elapsed), with 174 aperture_ik attempts over ~4
distinct box positions (scheduler revisiting near-identical candidates
whose connection edges deadline). original3 not_evaluated; 4.5GiB
preserved; 0 residuals; 7513 pre+post zero drift.

## Requirement

Q-20261121-2 per docs/plans/G10_LOCAL_CHECK_ACCEPTANCE_20261121.md.

## Pointers

- docs/status/evidence/g10_local_check_repair/20261121/claude_eval/REPORT.md
- Thread: docs/agents/discuss/2026-11-21_1204_g10-local-check-claude.md

## Pitfalls hit

- The prorated connection budget (remaining-deadline semantics) is not the
  nominal 2s: read `budget_s` from the archived request CDR, not the source
  constant, when tallying deadline causes.
