# 2026-10-16 -- Correct post-release geometry and replay exact depth

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed to first full simulation motion/release but failed measured map confirmation. Fixed typed legacy slot view orientation container->base, and typed depth crop now uses admitted container slot plus measured dimensions, not physics command_size. Actual caller regression with rotated container and conflicting physics size passes; 14 focused tests/build pass.

Offline saved depth plus exact stamped TF from corridor_cycle01 bag reproduces old crop exactly (12454 input, 323 kept). Corrected measured crop keeps 296 points, still above min30. Thus geometry mismatch is repaired but insufficient evidence that it caused zero mapper footprint hits. Next replay mapper filtering/raster stages on preserved points, including floor-through and height confirmation. No new simulation, GT-fed occupancy, whole-chain completion or speedup claim. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/placed_crop01/manifest.json`
- `docs/status/evidence/placement_prior/g1/placed_crop01/replay.py`
- `docs/status/evidence/placement_prior/g1/placed_crop01/result.json`
