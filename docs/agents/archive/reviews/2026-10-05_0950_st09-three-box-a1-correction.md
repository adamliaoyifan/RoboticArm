# 2026-10-05 -- Three-box attempt 1 corrected attribution

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

The requested operator prompt is a new workflow change, not current M3 or
hardware-driver behaviour. Attempt 1 was not blocked by `SuitcaseViewWait`:
that timeout is disabled and its log line was informational.

Keep the workflow work and A1 repair separate. A1 passed generation-4
YOLO/tracker readiness and then sampled only `hold_track` during authorization.
First determine whether a valid fresh measure was present in the existing
`DetectionFrame` window but hidden by the current latest-only selection.

## Acceptance

- No RGB pixel-difference gate is enabled or credited with repairing A1.
- An offline replay or focused fixture classifies A1 at the detection-window
  or upstream segmentation/filter boundary.
- If a valid measure exists in-window, selection uses only the newest
  post-epoch, same-generation, exact-stamp, support-valid frame within the
  existing age limit; held clouds and previous generations remain
  unauthorized.
- Interleaved measure/hold, all-hold, and pre-epoch in-flight join completion
  cases have focused regressions.
- Operator-cycle acceptance remains independently defined in the 09:40 note.

## Pointers

- `docs/agents/reviews/2026-10-05_0940_st09-three-box-operator-cycle-gate.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `plan/2026-10-05_st09-three-box-quick-track.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_run03_a1/`
