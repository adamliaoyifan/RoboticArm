# 2026-09-22 -- Remap does not cap detection rate

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Renaming the driver topic to image_hw does not limit rate. Mapped raw stayed
at the camera period. YOLO was slower because of its own callback and the
launch cap, and DetectLuggage is a service rather than a camera-rate loop.

## Pointers

- `src/luggage_perception/launch/d555_canonical_pipeline.launch.py`
- `/home/adamliao/work/orin_perception_pack_20260921/previous_discussion/orin_d555_discussion_20260921/eng/2026-09-20_1728_orin-max-rate-raw.md`
- `/home/adamliao/work/orin_perception_pack_20260921/previous_discussion/orin_d555_discussion_20260921/eng/2026-09-20_1730_preprocessed-rate.md`
