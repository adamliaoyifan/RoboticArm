# 2026-10-05 -- Three-box attempt 1 detection decision

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Keep fresh measured geometry as the pick authorization requirement and keep
the 5.0 s authorization cap. Attempt 1 failed earlier: box 2 never produced a
post-spawn RGB update or matching-generation fresh measurement. A longer or
unbounded authorization wait is therefore unsupported by the evidence.

Before attempt 2, enable and rehearse the existing `SuitcaseViewWait` for a
carryon-to-standard simulation replacement. Use a 10 s readiness timeout and
start the unchanged authorization window only after post-epoch RGB update and
matching-generation semantic readiness exist.

## Acceptance

- `hold_track` never authorizes a pick or satisfies acquisition readiness.
- Simulation readiness requires post-epoch RGB change/settling followed by
  matching-generation semantic readiness; timeout is 10 s and has the distinct
  `DETECT_SUITCASE_NOT_UPDATED` reason plus boundary stamps.
- A non-scored two-spawn rehearsal observes fresh measured support for the
  standard box and tears down with one `/clock` and no residual processes.
- The repaired candidate is committed, rebuilt and frozen before scored
  attempt 2; the scored sequence restarts from box 1.

## Risks

- Attempt 1 shows no recovery for about 66 s after box 2 spawn, so changing
  only `max_elapsed_sec` is likely to consume another scored attempt without
  addressing the camera/render/epoch boundary.
- The gate must remain valid on hardware: it relies on acquisition stamps and
  request identity where available, not Gazebo model names or ground truth.
  Hardware without a spawned-box epoch keeps its current path.

## Pointers

- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `plan/2026-10-05_st09-three-box-quick-track.md`
- `/tmp/elfin-st09-converge-i/docs/agents/eng/2026-10-05_0919_st09-three-box-a1.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_run03_a1/`
