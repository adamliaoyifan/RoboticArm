# 2026-09-22 -- Architecture delta: 15 Hz YOLO, stamp-keyed 5 s rings

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

The intended 3D path (mapped image stamp → TF at that stamp → world box) is
already the contract. Change launch/rate for 15 Hz YOLO, keep per-stream
stamp maps not one global dict, and treat a 5 s horizon as joints/TF first;
full RGB-D×5 s is optional memory, not required for look-then-move.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `.cursor/rules/perception-data-pipeline.mdc`
- `src/luggage_perception/luggage_perception/stamp_ring_buffer.py`
