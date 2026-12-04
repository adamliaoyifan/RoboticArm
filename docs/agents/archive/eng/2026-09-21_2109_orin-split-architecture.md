# 2026-09-21 -- Orin split vs architecture: buffer lookup, YOLO rate, laptop role

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

User's Orin-owns-sensors split matches the hardware contract. Buffer-then-query
is already the preprocessor's job, not a consumer nearest search. YOLO can
follow the 15 Hz camera if launch stops rate-capping it; 3D still needs the
YOLO colour stamp, not latest-after-inference. Laptop is planning plus CPS
and scene TF, not planning-only.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `docs/hardware/real_deployment_pickup_control.md`
- `src/luggage_planning/launch/hardware_pick.launch.py`
- `/home/adamliao/work/orin_perception_pack_20260921/20260921_orin_perception_latest_frame.md`
