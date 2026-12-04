# 2026-10-26 -- D555 0.52-6 m is optical-axis Z

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

O0 metric for the D555 0.52-6 m occupancy filter is optical-axis depth Z, not Euclidean ray length. Datasheet Min-Z / Ideal Range and aligned-depth millimetres are the same quantity. Ray-range language stays drop-versus-truncate: out-of-Z points add neither occupied nor free, and OctoMap must not apply its Euclidean maxrange clip. Layering remains occupancy preprocess then same-stamp ULD transform then ULD domain then incremental update.

## Pointers

- `docs/agents/discuss/2026-10-26_1727_occ-octomap-observer-g1.md`
- D555 Datasheet v1.1: Min-Z ~52 cm, Ideal Range 60 cm to 6 m
- `/tmp/elfin-occ-dual-backend-plan/docs/plans/OCC_OCTOMAP_OBSERVER_G1_20261026.md`
