# 2026-10-16 -- Prior lifecycle repair and initial-map audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Checkpoint e6f7d832. Motion/OCC driver previously destroyed nodes and shut context while main executor and dedicated TF worker still ran. Now stop and join workers first; behavioral ordering test passes and 5 actual ROS/TF subprocess probes exit cleanly. Same acquisition-only simulation dynamic_acquisition04 now returns normal code 1 at intentional pre-pick stop, no prior native abort (previous code 250). One live repetition is scoped evidence, not reliability proof. No pickup/place, all sim/bridges stopped, goal and CORE remain incomplete.

Historical G3 score_run02 final map audited: release_integrated, cargo_observed=false, last_settle empty, default occupancy_confirmed=true. Cannot substitute it for measured confirmed OCC. Existing cargo-only integration rejects empty clouds and removes endpoints below floor+0.05 m. Initial observed free space needs a separate full-depth observation path owned by perception/mapper, preserving exact stamp/TF, static-wall versus cargo semantics and unknown cells. Documented ownership decision; no map mutation/relaxation implemented. Next concrete work is that measured bootstrap path and functional validation, followed by full offset cycle and performance.

## Pointers

- docs/status/evidence/placement_prior/g1/lifecycle01/checkpoint.json
- docs/status/evidence/placement_prior/g1/lifecycle01/historical_map_audit.json
- docs/status/evidence/placement_prior/g1/dynamic_acquisition04/result.json
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
