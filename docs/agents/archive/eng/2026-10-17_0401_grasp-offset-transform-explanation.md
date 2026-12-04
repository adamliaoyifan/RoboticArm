# 2026-10-17 -- Grasp offset propagation design clarification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Explained the read-only placement prior chain: freeze a confirmed OCC/world snapshot; jointly screen box goals and validated suction candidates using the full rigid tool geometry; retain G = T_box_tcp; compose pick TCP from measured pickup box pose and G. After attachment, use authoritative measured G to recompute place TCP while preserving the selected box goal. Convert TCP targets to the planner link with the calibrated fixed link-to-TCP inverse. Whole-arm IK, path collision checks, insertion and unloaded retreat remain required; rigid tool screening alone is not route certification. A box-frame offset rotates differently in pick and place world frames and must not be copied as a world-frame translation. Standard-box prefetched results remain hypotheses until measured geometry and contact candidates are admitted.

This turn changes no product code, runs no services or motion, and makes no new feasibility or performance claim. Inputs include timestamped frame transforms, box geometry and directed axes, measured suction patches, complete tool collision model, confirmed snapshot identity, target box pose candidates, and current joints for final planning.

## Pointers

- `docs/architecture/eef_sensor_frames.md`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md` (Grasp and tool boundary; Hardware place planning boundary)
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
