# 2026-10-19 -- ULD RL interface and state ownership clarification

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Explained the current research implementation to the user: PlacementTrainer accepts
immutable TrainConfig and a fresh output directory; policy inputs are occupancy,
hull prior, current box dimensions and masked geometric candidates. Policy selects
a candidate, which the environment resolves to a resting box-center pose in
container_link. Geometry, grid, truth world, occupancy encoding, support extraction,
candidate checking and generation have separate responsibilities. Configuration
is supplied through YAML or dotted CLI overrides before construction; world,
episode, rollout and optimizer state must only advance through owner methods.
Python public attributes are not a complete enforcement boundary. No new code or
training verification was performed for this clarification. Motion feasibility
remains an optional evaluator; geometric validity alone does not certify reachability.

## Pointers

- research/step-bpp-topk/topk/packing_rl/trainer.py
- research/step-bpp-topk/topk/packing_rl/config.py
- research/step-bpp-topk/topk/packing_rl/env.py
- research/step-bpp-topk/topk/packing_rl/records.py
- docs/architecture/container_geometry.md
