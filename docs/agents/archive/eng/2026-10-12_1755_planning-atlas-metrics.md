# 2026-10-12 -- Planning atlas metrics

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Built a collision-aware atlas for `scene_tf_deploy_update.yaml` and
turned it on with strict identity. Empty-floor placement of the
measured 20-inch box keeps 828 feasible cells. Scores split from a
single 1.0 into 1.3 (788 reachable) and 0.7 (40 unreachable). The
selected cell stays the deep corner and is reachable. Its contact
seed is 3.4 cm from the contact point. No cell was hard-rejected.

## Pointers

- `docs/status/evidence/planning_atlas/2026-10-12_yaw180/metrics.json`
- `src/luggage_planning/data/reachability_atlas_deploy_update/`
- `src/luggage_planning/config/atlas_runtime_deploy_update.yaml`
