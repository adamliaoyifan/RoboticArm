# 2026-10-17 -- Deployment-bound physical mesh resource loading

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Added offline-tested boundary asset loader requiring deployment scene revision, geometry hash and raw resource SHA. Resolves the same configured collision asset as scene_manager or explicit override, bounds file reads, and exposes canonical mesh identity separately. Moved existing STL parser into ROS-free luggage_description module and retained planning client's compatibility imports, avoiding perception dependency on planning.66 asset/mesh/ray/vacuum regressions pass; description, perception and planning builds pass.

Current installed collision resource compared against exact captured PlanningScene: all8000 triangles bitwise equal, object pose matches configured container transform, mesh local pose identity. Scene/geometry expectations came from captured Prepare response; resource hash came from inspected installed file, independently compared against captured mesh. This is not live hardware-owner attestation, especially with possible mesh overrides/decimation. No live scene/OCC mutation or node run. Loader remains unwired; next bounded local measured storage/query and owner integration. Original-target full route, hardware deployment, scored execution and performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/boundary_assets01/result.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/luggage_perception/depth_boundary_assets.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_description/luggage_description/stl_geometry.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
