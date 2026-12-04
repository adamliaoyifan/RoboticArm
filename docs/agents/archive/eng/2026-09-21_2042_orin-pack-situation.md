# 2026-09-21 -- Unpack Orin perception pack and current situation

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Unpacked `orin_perception_pack_20260921.tar.gz` to
`/home/adamliao/work/orin_perception_pack_20260921`. Camera 15 Hz is already
solved; YOLO was rate-capped; DetectLuggage 3D is still blocked by device vs
host clocks plus missing laptop TF. This `elfin_humble_ws` tree still uses
the preprocessed exact-join path and does not contain `perception_site.launch.py`.

## Pointers

- `/home/adamliao/work/orin_perception_pack_20260921/INDEX.md`
- `/home/adamliao/work/orin_perception_pack_20260921/20260921_orin_perception_latest_frame.md`
- `src/luggage_perception/launch/d555_canonical_pipeline.launch.py`
- `docs/architecture/sensor_data_pipeline.md`
- `docs/hardware/real_deployment_pickup_control.md`
