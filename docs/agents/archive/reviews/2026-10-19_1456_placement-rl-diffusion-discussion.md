# 2026-10-19 -- Placement RL and collision-aware diffusion discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User's two-layer RL-placement/diffusion-motion description is a proposed
architecture: inspected research model files still contain CVAE, while
PROGRESS records the older G1 results. Research HEAD is
`a5b4daf3985f40aa983cb2e6790e0bc4461267dc`; main workspace HEAD is
`a920f4bd0a1549447da059c5a62461d05095b35c`. Existing dirty files preserved.

Interpreted the ambiguous phrase “诺塔汉” provisionally as Tower of Hanoi.
The useful analogy is state transitions, precedence, blocking and long-horizon
decision making, not its fixed recursive solution or disk-size rule. Packing
has continuous poses, geometry, changing arrivals and motion feasibility;
without permission to rearrange placed boxes it is not a rearrangement task.

Recommend candidate-based RL over box/grasp/placement options, conditioned on
measured occupancy, robot state and known buffer. Reward actual confirmed
placements and multi-box outcomes, feed motion failures and costs back, and
distinguish bounded planner failure from mathematical infeasibility. Start
with a frozen classical motion teacher before introducing a learned provider.

For full candidate paths, conditional trajectory diffusion/MPD is a closer
starting point than directly copying receding-horizon Diffusion Policy.
Different noise seeds generate K proposals, not K guaranteed distinct valid
paths. Train on validated, diverse teachers; optionally add differentiable
collision costs on predicted clean paths and use inference-time cost guidance.
Noisy diffusion states need not themselves be feasible robot trajectories.
Independent final validation still checks dense edges, attached payload,
self-collision, endpoints, limits, retiming, release and retreat. Preserve
failures for feasibility/value supervision, not unlabelled positive imitation.
No experiments, model changes, speed or success claims made.

## Pointers

- `research/step-bpp-topk/topk/model/cvae.py`
- `research/step-bpp-topk/PROGRESS.md`
- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
- https://diffusion-policy.cs.columbia.edu/
- https://arxiv.org/abs/2412.19948
- https://github.com/joaoamcarvalho/mpd-splines-public
