# 2026-10-20 -- ULD saved packing visualization

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Postprocess completed campaign without changing models or scored data. Current
validation-selected seed2 places 30.86 boxes per batch. Generated standalone
100-case interactive HTML, serialized scene geometry, CSV order, representative
four-stage PNG and 35-frame GIF. Representative case selected nearest median,
not best. Box numbers indicate placement order; arrival numbers remain separate.
Verified 3,086 box geometries/count/volume; 6,977 JS step counts and controls pass
with DOM adapter; actual headless Chrome initial render inspected. Fixed static
label occlusion. Preserved browser sandbox failure then approved retry success.
No ROS/sim/robot execution. Geometric cuboids, not detailed suitcase meshes.

## Pointers

- docs/status/evidence/uld_batch_policy/visualization/README.md
- docs/status/evidence/uld_batch_policy/visualization/manifest.json
- docs/status/evidence/uld_batch_policy/visualization/viewer_checks.json
- docs/status/evidence/uld_batch_policy/visualization/browser_preview.png
- docs/status/evidence/uld_batch_policy/campaign01/run/results/seed2/summary.json
