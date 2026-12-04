# 2026-10-08 -- Center-reach relative TF and box counts

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Thirteen collision-aware atlases, with a 15 degree contact cone, selected
pedestal height 1.02 m and a 0.30 m forward shift. `container_link` in
`elfin_base_link` is xyz `(0, -1.2, -1.02)` m, yaw `-pi/2`. The center
region is fully reachable and the edge is 38.6% reachable. A greedy
footprint pack on that grid counts 17 carryon, 14 standard, and 7 large.
Volume ceilings are higher and are not the placed counts. No n=3 run.

## Pointers

- `plan/2026-10-08_relative-tf-max-boxes.md`
- `docs/status/evidence/base_container_tf/2026-10-08_center_reach/manifest.json`
- `docs/status/evidence/base_container_tf/2026-10-08_center_reach/figures/reach_slices.png`
- `docs/status/evidence/base_container_tf/2026-10-08_center_reach/figures/pack_footprints.png`
