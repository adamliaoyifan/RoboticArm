# 2026-11-19 -- Online packing along a reachable boundary

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Recommend bounded adaptive depth expansion, orthogonal boundary/adjacency
candidates and geometry-only residual-space quality for unknown-arrival robotic
packing. This is a design proposal, not an implemented or verified improvement.
No future box catalog, learned arrival distribution, margin changes or extra
observation actions are assumed. Exact offline optimality cannot generally be
guaranteed with irreversible decisions and unknown future arrivals.

Reachability belongs to target+grasp+payload+entry/contact/retreat+current scene,
not a permanent 2D circular mask. An arc may guide sampling; never rotate boxes
radially just to follow it or hard-delete unknown/zero-seed regions. Keep current
allowed horizontal orientations and measured geometry. Search deep floor bands
first with finite coverage quanta across lateral anchors/grasp alternatives;
advance toward opening rather than exhaust a whole dense band or jump to centre.
Keep best certified incumbent and use remaining authorized budget to compare
compact alternatives. Do not call finite failure unreachable or floor full.

Within the same layer/depth band, compare wall/neighbour adjacency, preservation
of large empty rectangular regions, fragmentation and access geometry. Maximal
empty spaces may overlap: never sum their volumes as free volume. Geometry-only
access/space proxies rank proposals; they cannot certify future motions or infer
unknown future-size probabilities. Avoid arbitrary weighted sums/seed thresholds;
use transparent priorities/Pareto comparisons and validate tradeoffs on held-out
sequences available only to evaluators.

## Pointers

- `docs/agents/reviews/2026-11-19_1915_original3-failure-triage.md`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- https://www.mdpi.com/2227-7390/11/8/1912
- https://arxiv.org/abs/2108.13680
- https://kwpoon.github.io/collections/2024_PPN_Pack/PPN-Pack_Placement_Proposal_Network_for_Efficient_Robotic_Bin_Packing.pdf
