# 2026-09-22 -- Plan: no compression on the perception path

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

The observation plan now forbids JPEG/PNG on the Orin detect path. Full
images stay on the Orin. The switch carries joints, TF, YOLO boxes, and
DetectLuggage, not compressed camera frames.

## Pointers

- `docs/agents/eng/2026-09-22_1438_revised-observation-todos.md`
- `src/luggage_perception/config/preprocessor_d555_live.yaml`
- `deployment_ws/src/elfin_trajectory_executor/launch/d555_rgbd.launch.py`
