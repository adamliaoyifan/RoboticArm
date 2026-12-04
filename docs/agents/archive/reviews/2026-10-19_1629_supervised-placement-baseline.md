# 2026-10-19 -- Supervised placement before RL

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified architecture versus training: MLP can be trained by supervision
or RL. A supervised candidate scorer is an appropriate initial hypothesis
when a teacher supplies placement costs or preferences; RL is not required
merely because deployment makes sequential decisions. Directly evaluating a
cheap heuristic is the first baseline, learning adds value when amortizing
costly geometric/motion probes or sequence search.

Recommend legal candidate generation, scene/box/candidate features, supervised
ranking or cost prediction, and independent motion validation. Flattened
occupancy plus MLP is a small-grid baseline, not a demonstrated scalable
choice; spatial encoders can be compared later. Inputs need grasp, robot
state and relevant tool/frame identities if the scorer predicts arm-specific
feasibility. Raw pose regression may average mutually exclusive placements.

Labels from one-step heuristics only distill those heuristics. Long-horizon
labels require bounded continuation/search or actual sequential outcomes;
their quality is bounded by teacher and future-arrival assumptions. Keep
teacher search budget and unknown outcomes distinct. Generate physically
consistent scene sequences, split by scene/sequence family, and include
states visited by the learned policy. Measure complete-sequence outcomes
against direct heuristic/search baselines. RL becomes an option for improving
long-term outcomes beyond available labels, not a prerequisite. No model,
dataset or experiment created in this discussion.

## Pointers

- `docs/agents/reviews/2026-10-19_1516_dense-accessibility-reward.md`
- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
