# 2026-10-08 -- Picture of the 1.25 m pick footprint

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

No new simulation. The figure uses the recorded pick from
`docs/status/evidence/two_box_confirm/2026-10-08_n3_p04_filter01/`.

## Summary

The authorized suitcase is a measured pose and a measured size, drawn on the
1.0 m pickup platform. Its width is 1.246 m, so the footprint runs from world
x 0.06 m to 1.31 m and sticks 0.44 m past the platform toward the arm. Other
frames of the same instance reported 0.630 m. Those frames did not store a
center, so the 0.63 m rectangle is not drawn on the platform. The 1.246 m
point cloud was not saved. The cloud in the figure is the later 9037-point
cloud at 136.026 s, span 0.66 x 0.43 m in the camera frame.

## Evidence

- `docs/status/evidence/two_box_confirm/2026-10-08_n3_p04_filter01/pick_size_scene.png`
- `docs/status/evidence/two_box_confirm/2026-10-08_n3_p04_filter01/pick_size_scene.json`
- renderer `scripts/st09_i/render_pick_size_ambiguity.py` in worktree `/tmp/elfin-st09-converge-i`

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_1427_pick-size-scene.md`
