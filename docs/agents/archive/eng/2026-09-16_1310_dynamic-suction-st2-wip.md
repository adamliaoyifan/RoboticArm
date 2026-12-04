# 2026-09-16 — ST-2 suction-patch evaluator WIP (B0/B2/B4/B5/B7 pass; B1/B3/B6 open)

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: open

## Summary

ST-2 generation 2 (user-directed parallel development while ST-1's A5
real-cell recording is pending) implemented on
`agent/eng/dynamic-suction-st2` @ `5219dbc` (worktree
`../elfin_humble_ws_dyn_st1`, base ST-1 `5cc5511`):

- `luggage_description/suction_contact_model.py` + shipped
  `config/suction_contact_model.yaml` (0.18 x 0.18 envelope, strict
  loader, SHA-256 identity; B0 gate green);
- `luggage_perception/suction_height_map.py` (5 mm top-plane grid,
  5x5 robust smooth, raw medians kept for step detection);
- `luggage_perception/suction_patch_evaluator.py` (plan-B gates;
  tilt-invariant detrended step-violation map consumed via integral
  images; adaptive bounded scan; deterministic ranking/separation;
  `suction_identity_mismatch` consumer gate);
- `SuctionCandidate.msg`, `DetectedLuggage.suction_candidates`, adapter;
  detector-node wiring (startup config requirement + logging, identity
  echo, `DETECT_NO_SEALABLE_PATCH`);
- B0-B7 suites in `dynamic_suction_acceptance.py` + B7 golden fixture.

Acceptance at `5219dbc` (`--soak-seconds 20`): A0-A4, B0, B2, B4, B5,
B7 PASS; B1 (on_surface 0.988 vs 1.00), B3 (island 1/36 + rotated-island
component isolation), B6 (evaluator p95 107 ms vs 50 ms) FAIL — details
and next steps in the thread post. 20/20 plain-pytest unit cases pass;
perception suite 585 pass (1 pre-existing unrelated skip pattern).

## Pointers

- Thread: `docs/agents/discuss/2026-09-16_1021_dynamic-suction-st2-gen2.md`
- Commit: `agent/eng/dynamic-suction-st2` @ `5219dbc`
- Plan: `docs/plans/dynamic_top_surface_and_suction_patch.md` (B gates)
- Scratch acceptance run: `/tmp/dsa_b_scratch` (not durable evidence;
  rerun for the scored run once B1/B3/B6 pass)

## Open

- B1/B3/B6 fixes (see thread post next-steps list); then the full
  20-min-soak scored evidence run, ST-2 closure, and ST-3 unblocking.
