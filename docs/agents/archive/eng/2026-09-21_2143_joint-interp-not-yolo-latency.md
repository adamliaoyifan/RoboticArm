# 2026-09-21 -- Joint interpolation vs YOLO publish-latency compensation

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Perception should interpolate FK at the image stamp, not at YOLO publish
time. The image-to-publish delay is inference latency. Using it to warp the
box to "now" is the latest-TF defect. Stamped TF lookup already interpolates
joints if clocks match.

## Pointers

- `docs/architecture/motion_compensation.md`
- `src/luggage_perception/scripts/luggage_detector_node.py`
- `src/luggage_perception/scripts/sensor_preprocessor_node.py`
