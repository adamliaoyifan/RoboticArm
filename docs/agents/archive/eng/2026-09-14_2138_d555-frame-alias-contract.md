# 2026-09-14 -- D555 frame alias contract

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Made the product contract explicit that `camera_link` and `d555_link` are the
same pose, joined by identity. Retired the historical CAD-datum gate locally,
kept the locked ChArUco optical transform and all numerical TF parameters
unchanged, and strengthened the hand-eye regression around the realized
`T_end_optical` closure.

## Verification

- Focused D555/EEF tests: 31 passed and 2 subtests passed.
- S20 xacro expansion and `check_urdf`: passed.
- Full locked camera mount verifier: passed.
- S30 standalone expansion: not run because the existing
  `elfin_description` install rules do not install `S30.urdf.xacro`.
- `git diff --check`: passed.

## Pointers

- `docs/architecture/eef_sensor_frames.md`
- `docs/plans/d555_handeye_calibration.md`
- `docs/agents/reviews/2026-09-14_2115_d555-link-closure-path.md`
- `14fd2a9`
- `src/luggage_description/urdf/realsense_d435.urdf.xacro`
- `src/luggage_description/test/test_handeye_layer3.py`
