# 2026-10-08 -- Figure capture package

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Added `luggage_viz`, a configurable figure-capture node. It subscribes to the topics named in YAML and writes a placement-map PNG plus HTML, and a camera PNG, on a timer.

## Pointers

- `src/luggage_viz/README.md`
- `src/luggage_viz/config/figure_capture.yaml`
- `src/luggage_viz/test/test_figure_capture.py`
