# 2026-10-08 -- Pedestal height does not open the container

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

For one fixed base and a suction normal within about 20 degrees of
straight down, keep the pedestal at 0.86 m and place `container_link` at
`(0, -1.0, -0.86)` m in `elfin_base_link`, yaw `-pi/2`. That is the
collision-aware layout stop at base offset `(0.5, 0, 0)`. Raising the
pedestal 0.4 m cut that coverage from 25.3% to about 12%. A kinematic
scan from 0.45 m to 1.25 m changes interior overlap by about one point
near 0.86-1.05 m. Closer than 0.5 m increases the free-space overlap but
was not collision-checked.

## Pointers

- `src/luggage_planning/data/layout_atlas_s20/summary.yaml`
- `src/luggage_planning/data/layout_atlas_s20/union.npz`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/data/reachability_atlas/forward_sweep_results.yaml`
