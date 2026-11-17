# 2026-10-08 -- Second-box 1.25 m measurement reproduced, not authorized

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Same command as `2026-10-08_n3_p04_filter01`: `scripts/st09_i/s5_m3_run.sh --n 3`,
scene `scene_tf_deploy`, sequence `carryon,standard,carryon`, domain 7, headless.
Output `docs/status/evidence/two_box_confirm/2026-10-08_n3_repro_scene01`.
Driver rc 1. Stack stopped. Sim residuals were zero afterward.

## Summary

On the standard box the 1.25 m pattern returned at 131.934 s and 132.000 s:
instance mask 0 pixels, semantic mask 66020 nonzero, 15226 measured points,
reported size 1.256 × 0.411 m, reason `DETECT_TARGET_ASSOCIATION_AMBIGUOUS`.
Support on those two frames was `DETECT_SUPPORT_UNSTABLE`, so they were not
a full-3D pick. The next bound frame, 132.067 s, measured 0.637 × 0.406 ×
0.277 m with support ok. Authorization at 133.320 s used that size. The box
reached HOME.

The RGB of 131.934 s was not kept: the capture stores eight bundles and later
frames replaced it. Saved frames show two boxes on one suitcase, a live
`box` and a `temporal_hold` with almost the same rectangle, and an empty
instance mask. The third carry-on authorized 0.505 × 0.363 × 0.247 m and
then stopped at `PLANNING_BUDGET_EXHAUSTED` with zero probed slots.

## Pointers

- `scripts/st09_i/s5_m3_run.sh`
