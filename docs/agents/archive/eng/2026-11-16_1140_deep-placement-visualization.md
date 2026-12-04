# 2026-11-16 -- Deep placement collision visualization

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Rendered all 63 preserved local cases in standalone offline Plotly HTML; generated three-box overview and original01 top/side views for each box. Recovered entry envelope from TCP times inverse envelope-to-TCP, release envelope from request pose, actual involved obstacle geometry from PlanningScene and contacts transformed world to container. Representative contacts: box1 ULD; box2 OCC scene box; box3 placed-box scene geometry. Nominal requested final box is distinguished from entry/release envelope. No planning or execution. Static hull lines denote bounds, interactive ULD is actual scene mesh. Visual inspection of box1 and box2 PNG completed; generated data and manifests include exact inputs and coordinates. OCC scene collision boxes may aggregate voxels and are not necessarily individual native-resolution cells.

## Pointers

- `docs/status/evidence/deep_placement/20261116/visualization01/README.md`
- `docs/status/evidence/deep_placement/20261116/visualization01/interactive.html`
- `docs/status/evidence/deep_placement/20261116/visualization01/render.py`
- `docs/status/evidence/deep_placement/20261116/visualization01/geometry.json`
