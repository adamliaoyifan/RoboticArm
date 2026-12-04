# 2026-10-05 -- Attempt 1 observability boundary

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Attempt 1 proves that Box 2 detection reached top estimation and raw-depth
lookup, then failed closed because every sampled source was `hold_track` and
support fitting was skipped. It does not preserve enough segmentation/filter
data to identify whether the held cloud came from Box 2 or the prior epoch.

No perception behaviour should change from this evidence alone. Add bounded
boundary capture and reproduce outside the scored-attempt budget first.

## Acceptance

- Capture correlates box epoch, depth, mask, instance mask, exact join, filter,
  tracker and `DetectionFrame` by stamps, generation and instance identity.
- Capture records mask nonzero counts and raw/untracked/tracked point counts
  plus filter/tracker source transitions.
- A non-scored carryon-to-standard reproduction identifies the first divergent
  boundary or explicitly remains `not_evaluated` if no hold-only interval is
  sampled.
- Behaviour changes require that observation and a focused regression; no
  timeout, confidence, support or authorization threshold is relaxed.

## Pointers

- `plan/2026-10-05_st09-three-box-quick-track.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_run03_a1/`
