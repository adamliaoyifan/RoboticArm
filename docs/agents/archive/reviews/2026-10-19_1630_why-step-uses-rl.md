# 2026-10-19 -- Why STEP uses reinforcement learning

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Explained RL suitability for sequential decisions whose effects alter future
opportunities, with measurable outcomes but expensive or unavailable optimal
action labels and an affordable interaction environment. Distinguished this
from supervised imitation of a teacher or regression of immediate heuristic
scores. Multi-step teacher supervision remains a viable alternative.

Rechecked STEP paper IV: policy selects item-face pairs, external GOPT gives
placements, vector rewards represent volume and operational time, and a
preference-conditioned actor-critic is trained with PPO/RDP-MORL. Practical
reasons inferred from this setup include sequential packing effects, cheap
grid transitions and multi-objective decisions. These are an interpretation
of the formulation, not a claim the authors prove RL uniquely necessary or
superior to every supervised approach. STEP does not establish collision-free
robot motion learning for this workspace. No implementation or eval run.

## Pointers

- `docs/agents/reviews/2026-10-19_1629_supervised-placement-baseline.md`
- https://arxiv.org/html/2603.07800v1
