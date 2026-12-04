# 2026-10-03 -- Inch suitcase meshes

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Baked four lying suitcase sizes from the existing unit meshes. Spawn size is `(width, standing height, depth)` = `(X, Y, Z)`. The standing order height × width × depth is only a label. Catalog small/medium/large assets are unchanged.

## Pointers

- `src/luggage_description/luggage_description/suitcase_visual.py`
- `src/luggage_gazebo/models/sized_suitcases.json`
- `src/luggage_description/test/test_suitcase_visual.py`
