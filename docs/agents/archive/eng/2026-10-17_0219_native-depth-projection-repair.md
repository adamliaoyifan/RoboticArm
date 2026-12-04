# 2026-10-17 -- Native depth projection repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

4e10529c fixes simulator K/P to match native Ogre2 raster projection after installed-library reproduction. Nine tilted-plane pixels pass0.1mm gate; previous K negative control fails.17 tests+2 subtests, description build and SDF conversion pass. Hardware calibration untouched. No fresh whole-world acquisition or placement acceptance yet; full goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/renderer_projection01/summary.md`
- `docs/status/evidence/placement_prior/g1/renderer_projection_after01/result.json`
- `docs/architecture/sensor_data_pipeline.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
