# 2026-09-21 -- MOTION-OCC dump 3D replay video

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Generated dump-reconstructed Plotly 3D HTML and ffmpeg process videos for MOTION-OCC runs `2026-09-20_2032` (18.3 s) and `2026-09-21_1638` (16.0 s). No rosbag exists on either run; transit that never moved is a planned ghost, executed 1638 transit is the measured suction abort at the opening.

## Pointers

- `docs/status/evidence/motion_occ/2026-09-20_2032/replay_viz/index.html`
- `docs/status/evidence/motion_occ/2026-09-21_1638/replay_viz/index.html`
- `scripts/render_motion_occ_3d.py`
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
