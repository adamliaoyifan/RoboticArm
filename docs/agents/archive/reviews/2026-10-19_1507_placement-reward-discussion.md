# 2026-10-19 -- Placement policy and reward clarification

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified that a placement policy proposes/selects position and orientation,
then the environment validates or executes the action to obtain the next
state and reward. The provisional Tower-of-Hanoi analogy supplies blocking
and precedence heuristics, not a canonical normalized reward or packing
solution. Recommend candidate actions with cheap geometric legality masks;
expensive path feasibility still requires a motion evaluator.

Use confirmed packed volume and actual task costs as the main objective,
with optional bounded heuristic shaping for future access. Depth/height
preferences alone can reward placements that destroy future options.
Normalization sets scales but does not make a surrogate objective correct.
Evaluate trajectories of multiple placements, not only immediate reward.
Do not expose unknown future arrivals to the policy. No experiment, numeric
weight selection, implementation change, or runnable plan produced.

## Pointers

- `docs/agents/reviews/2026-10-19_1456_placement-rl-diffusion-discussion.md`
- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
