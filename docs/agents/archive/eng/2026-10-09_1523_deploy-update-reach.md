# 2026-10-09 -- Deploy update reach sample

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Wrote the deploy pedestal update on the opening centerline and sampled
tool-down reach on the 0.15 m interior lattice. 489 of 1270 samples are
reachable. Layers 4 and 5 have none.

## Pointers

- `src/luggage_description/config/scene_tf_deploy_update.yaml`
- `scripts/sample_deploy_update_reach.py`
- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_reach/summary.json`
- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_reach/reach.png`
