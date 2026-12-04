# 2026-10-17 -- Unknown floor cells traced to sampled ray coverage

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn produced exact collision/transform evidence. This continuation compares full owner map13/map16 arrays on identical grid geometry: 10426 unknown remain unknown, 23710 free remain free, 47 free become occupied, 17 occupied remain occupied. No free-to-unknown transition. Least-blocked candidate c017_020_f0_h0 intersects four pre-existing unknown bottom cells (18,20/22/24/26,0), at container x0.18, z0.555.

Offline exact-stamp TF and twelve captured optical clouds show 9/9/9/6 admitted ray samples crossing these cells, but zero selected by the existing 2000-ray stride/phase schedule. Every geometrically intersecting ray is independently checked with the production CargoVolumeMapper._raycast_indices; results agree. Only the initial three observation frames provide crossing rays, stride5 with moving ray order; later viewpoints do not cover these cells. This identifies a sampling-coverage mechanism for the four cells under the unchanged launch-default cap and fresh phase-zero assumptions; it does not claim all unknown cells have that cause. Source clouds and both split TF bags are hashed. No new runtime, motion, map writes or product changes.

Next available experiment is additional fresh frames through the existing bounded bootstrap-depth-samples option (up to8), preserving ray cap, terminal band, confidence thresholds and native collision checks. Reprocessing a captured cloud is diagnostic only, not new independent sensor evidence. Full goal remains incomplete; functional improvement requires a new measured test and the independent post-settle verification failure still requires raw comparison inputs.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_volume_transition01/manifest.json`
- `docs/status/evidence/placement_prior/g1/rotated_volume_transition01/result.json`
- `docs/status/evidence/placement_prior/g1/rotated_volume_transition01/ray_coverage.py`
- `docs/status/evidence/placement_prior/g1/rotated_volume_transition01/ray_coverage.json`
