# 2026-09-14 -- Calibration commit transplant

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Fetched `origin/ros2_humble` at `48e034b` and transplanted the current
workspace portions of upstream calibration commits `e44048a`, `d88807a`, and
`faf3807` onto `master` as `e93229b`, `6f71c18`, and `88ae2db`. Preserved the
local hardware launch's wall-time behavior while adding calibrated scene
markers. Upstream `48e034b` and the remainder of `faf3807` only modify the
sibling `deployment_ws`, which is absent from this checkout and was not copied
as an incomplete package.

## Pointers

- `src/luggage_perception/config/charuco_cc600_calibio_coarse.yaml`
- `src/luggage_description/config/handeye_cc600_20260911_21-38.json`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_description/config/mid360_origin.xacro`
- `src/elfin_description/rviz/overlay_livox_d555.rviz`
- commits `e93229b`, `6f71c18`, `88ae2db`
