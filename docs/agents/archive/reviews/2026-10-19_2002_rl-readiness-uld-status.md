# 2026-10-19 -- RL readiness and ULD migration status

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Research HEAD remains `a5b4daf3985f40aa983cb2e6790e0bc4461267dc`.
RL is not ready for the proposed ULD geometric placement curriculum:
upstream PPO environment config still uses 10x10x10 cuboids, default reward
wiring has the defects described in the preceding audit, and no ULD
sequential placement RL environment/training closure has been demonstrated.

ULD geometry is integrated on the Top-K side: elfin.yaml selects the exported
scene_tf_deploy_update scene and airport container reference mesh collision;
the seven-face usable hull is authoritative for placement. EMS proposals
are mapped into metric coordinates, settled and checked using the Elfin
oriented-box containment/support kernel. This adapter is not an RL migration.
The default cached scene.json exists and its container payload was inspected.
No training, simulator or readiness smoke test was run. Existing dirty edits
were preserved; only this role note was added.

## Pointers

- `research/step-bpp-topk/cfg/config.yaml`
- `research/step-bpp-topk/cfg/topk/elfin.yaml`
- `research/step-bpp-topk/topk/assets/scene_builder.py`
- `research/step-bpp-topk/topk/assets/container_hull.py`
- `research/step-bpp-topk/topk/placement/upstream_adapter.py`
- `research/step-bpp-topk/topk/placement/hull_filter.py`
- `research/step-bpp-topk/_artifacts/asset_cache/scene.json`
- `docs/agents/reviews/2026-10-19_1943_research-rl-reward-audit.md`
