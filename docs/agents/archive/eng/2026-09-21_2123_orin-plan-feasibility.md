# 2026-09-21 -- Feasibility of Orin buffer-lookup split

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

The split plus bounded stamp lookup is architecturally sound. Orin GPU at
~34 ms can follow 15 Hz in principle; measured YOLO stayed ~6.6 Hz after the
rate cap was lifted, so CPU/publish/overlay/executor time is the real limiter.
Unbounded latest-frame and laptop-planning-only remain defects.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `/home/adamliao/work/orin_perception_pack_20260921/previous_discussion/orin_d555_discussion_20260921/eng/2026-09-20_1730_preprocessed-rate.md`
- `/home/adamliao/work/orin_perception_pack_20260921/previous_discussion/orin_d555_discussion_20260921/eng/2026-09-20_1728_orin-max-rate-raw.md`
- `src/luggage_planning/launch/hardware_pick.launch.py`
