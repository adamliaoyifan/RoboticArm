# 2026-09-15 — ST-1 dynamic instance-derived top surface (A0-A4 pass, A5 deferred)

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done

## Summary

Implemented DYNAMIC-SUCTION ST-1 (plan `docs/plans/
dynamic_top_surface_and_suction_patch.md`, plan revision `5822d66`, base
`8f4d0a0`) on branch `agent/eng/dynamic-suction-st1` in worktree
`../elfin_humble_ws_dyn_st1`, passing commit `5cc5511` (clean tree):

- New ROS-free algorithm modules `instance_depth_component.py` (bbox
  band/growth isolation, mask erosion, instance-boundary step gate) and
  `dynamic_top_surface.py` (deterministic z-cluster + LSQ plane
  candidates, connected-support scoring where height never selects alone
  and <60% support area can never win, full-range 0-90° hull rectangle
  with PCA as diagnostic, aspect < 1.15 → yaw_valid=false).
- `PlatformFreeDetector.update(top_surface=...)` composes the dynamic top
  through the unchanged support/stability/catalog paths; detector node
  gained `top_surface_mode=dynamic` (exact-stamp depth + instance-mask
  buffers under the 15/1.0 s contract, stamped 4x4 TF matrix, fail-closed
  reasons, no legacy fallback); hardware_pick launch enables it.
- scene_tf removed from the detect path: no pickup_source read, crop
  without explicit workspace_center_xy fails closed at startup; catalog
  stays height-prior only.
- Eval `dynamic_suction_renderer.py` + `dynamic_suction_acceptance.py`
  (D1 entry point, locked config SHA-256 in T0).

Gates: A0-A4 all pass (A2 324/324 valid, xy P95 1.9 mm / max 2.4 mm,
top-Z P95 0.02 mm, size P95 3.3 mm, yaw P95 0.06°, zero false tops;
A3 36/36 correct, zero wrong-plane; A4 48/48 recovered, zero
never-bound violations; A1 six scene variants identical ≤1e-9).
**A5 is deferred by user decision (real-cell RGB-D recording scheduled
separately)** — the thread is closed `blocked` on A5 operator/recording
time, not `pass`; ST-2 stays dependency-gated until A5 runs and ST-1
closes pass.

Construction decisions worth review (documented in the evidence
manifest/config): synthetic camera uses the pf_r8 fixture intrinsics at a
2.2 m standoff (1.9 m crops the plan's A2 corner cases out of frame);
A2 bbox expansion is +5% per side (+10% per axis); A3's background
fraction is measured at ROI level; A4 uses box-frame double corner
notches (extent-preserving; the 40° column achieves ~26-32° measured PCA
bias, the coverage-gate-compatible ceiling, recorded per case as
`measured_bias_deg`).

## Pointers

- Evidence: `docs/status/evidence/dynamic_suction/2026-09-15_st1_a0a4/`
  (T0 manifest, T1 traces, RESULT.md; replay via
  `python3 -m luggage_perception.eval.dynamic_suction_acceptance
  --config <locked-config> --out <dir> --replay <case-dir> --stage top`)
- Thread: `docs/agents/discuss/2026-09-15_2157_dynamic-suction-st1.md`
- Commit: `agent/eng/dynamic-suction-st1` @ `5cc5511` (worktree
  `../elfin_humble_ws_dyn_st1`)
- Tests: `python3 -m pytest -q src/luggage_perception/test/` (566 pass)
  and `src/luggage_planning/test/` (305 pass) in the worktree

## Open

- A5 recording session (3 box sizes x 5 positions x 3 yaws, measured
  references) must be scheduled with an operator; then rerun the runner's
  A5 stage and close ST-1 pass to ungate ST-2. Full operator protocol:
  `docs/status/dynamic_suction_a5_protocol.md` (committed `e686808`).
