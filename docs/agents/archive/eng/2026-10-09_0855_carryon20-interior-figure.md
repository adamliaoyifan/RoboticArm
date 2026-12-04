# 2026-10-09 -- 20-inch interior packing figure

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Drew the 55 x 40 x 25 cm interior packing as a top view and a +Y end
view. Flat boxes are 42. The 0.29 m end gap adds 7 and the 0.32 m side
gap adds 4. A box on the 40 degree chamfer overlaps layer 2, so that
tilt does not raise the count.

## Pointers

- `scripts/render_carryon20_interior.py`
- `docs/status/evidence/base_container_tf/2026-10-08_center_reach/figures/carryon20_interior.png`
