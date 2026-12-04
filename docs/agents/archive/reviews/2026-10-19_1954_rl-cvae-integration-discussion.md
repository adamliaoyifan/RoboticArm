# 2026-10-19 -- RL and CVAE integration feasibility

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Source inspection supports building a hierarchical training loop, not an
existing turnkey joint trainer. CvaeProvider.propose accepts conditioned
requests and emits K unvalidated candidates; process_candidate repairs,
retimes and validates paths and release targets. Placement adapter currently
provides EMS proposals, not an RL policy. Missing pieces include a metric
scene placement-action environment, candidate-to-request adapter, sequential
execution/state updates, task rewards, and rollout-to-dataset ingestion.

Current conditioning encodes target xyz/yaw and contact translation, not
arbitrary SE(3) grasp orientation; restrict initial scope to supported grasps
or extend the contract. Kinematic validation alone is not confirmed placement.
The progress record reports zero learned valid@K; using that model alone as
the RL environment would conflate generator failure with target infeasibility.

Recommend verified teacher data and classical fallback, then freeze CVAE,
candidate generation and validator versions during each PPO rollout/update
cycle. Train placement policy using sampled action log probabilities and
actual execution feedback; update CVAE separately via supervised route data,
keeping versions, raw/repaired/fallback provenance and held-out families.
Alternating training is feasible in principle. Direct PPO on current CVAE
sample scores is not: they are latent prior scores, not trajectory action
likelihoods. A latent-action RL design is possible with an explicit learned
latent distribution and frozen decoder, but is a separate implementation.
No code, training or simulation changed/run in this discussion.

## Pointers

- `research/step-bpp-topk/topk/model/request.py`
- `research/step-bpp-topk/topk/model/provider.py`
- `research/step-bpp-topk/topk/model/cvae.py`
- `research/step-bpp-topk/topk/validate/pipeline.py`
- `research/step-bpp-topk/topk/placement/upstream_adapter.py`
- `docs/agents/reviews/2026-10-19_1943_research-rl-reward-audit.md`
