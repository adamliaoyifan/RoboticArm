# 2026-10-19 -- Learning for online robotic packing

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the proposed target as online robotic packing with uncertain measured
sizes/occupancy and unknown future arrivals, rather than an offline optimum.
Offline packing is already computationally hard; online information restrictions
and partial observability are separate difficulties. A general policy means
generalization over specified workload/geometry/noise distributions, not a
guarantee on arbitrary unseen arrivals or a clairvoyant optimum.

Recommend hierarchical learning with placement/grasp proposals, a conditional
multi-trajectory policy, and verifier/execution feedback. Placement conditioning
must include robot/grasp context unless fixed by contract. Reward successful
verified settled placement, not proposal acceptance; include retreat feasibility.
Train geometry first, then motion feasibility/cost on policy-induced states, then
alternating upper/lower optimization and sensor-noise curricula. Timeout labels
must remain unknown/budget-exhausted, not proofs of infeasibility. Retain failure
data. Planning can provide demonstrations and supervision without being an online
dependency for every proposal. A clairvoyant teacher supplies a relaxed benchmark
or training critic target, not a realizable online pose label by default.

Current geometric RL is the first stage only. No code changes or new performance
claims. Proposal preserves analytical geometry/collision checks as validity gates
while learning the decisions and trajectory proposals across the full task.

## Pointers

- research/step-bpp-topk/topk/packing_rl/env.py
- research/step-bpp-topk/topk/packing_rl/README.md
- https://arxiv.org/abs/2006.14978
- https://arxiv.org/abs/2108.13680
- https://kwpoon.github.io/collections/2024_PPN_Pack/PPN-Pack_Placement_Proposal_Network_for_Efficient_Robotic_Bin_Packing.pdf
