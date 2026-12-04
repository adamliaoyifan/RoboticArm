# 2026-09-21 -- MOTION-OCC replay uses 7-face hull

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Replay drawing used the legacy `inner_size` cuboid. It now uses the scene_tf 7-face inner hull (AABB minus the +Y triangular prism, pentagon end walls) plus the door aperture. Regenerated `2026-09-20_2032` and `2026-09-21_1638` HTML/video (15 hull edges). Collision remains the STL; this hull is the usable-space kernel.

## Pointers

- `scripts/render_motion_occ_3d.py`
- `scripts/render_motion_occ_replay.py`
- `docs/architecture/container_geometry.md`
- `docs/status/evidence/motion_occ/2026-09-20_2032/replay_viz/index.html`
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
