# 2026-10-19 -- Geometric placement RL then motion-aware adaptation

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Agreed that geometric packing RL can pretrain a placement policy on varied
box sequences before introducing expensive motion feedback. Stage one still
enforces ULD hull, overlap, support and allowed orientation, with geometric
state transitions explicitly labelled as abstract placement. It cannot
establish robot reachability or transport/retreat feasibility.

Recommend consistent candidate/action contracts across stages, fixed or
represented grasp semantics, optional cheap static reachability priors, and
motion-aware policy adaptation using actual verified transitions. Failed
motion must not commit occupancy. Distinguish candidate infeasibility from
bounded search/generator failure. An independent trajectory policy cannot
repair a fundamentally unreachable placement unless the upper policy gets
feedback or can revise the action. Frozen reliable teacher/fallback during
initial adaptation avoids penalizing placement for an untrained CVAE.

Training sequences may be sampled or known to the environment, but actor
visibility must match online versus known-manifest deployment. Count and
volume are distinct objectives for variable sizes; specify ordering,
buffer/reordering and skip permissions. These are design recommendations,
not an implementation or a measured transfer/success claim.

## Pointers

- `docs/agents/reviews/2026-10-19_1954_rl-cvae-integration-discussion.md`
- `docs/agents/reviews/2026-10-19_1943_research-rl-reward-audit.md`
- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
