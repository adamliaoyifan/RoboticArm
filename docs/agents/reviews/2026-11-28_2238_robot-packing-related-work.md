# 2026-11-28 -- Robotic online packing related work and novelty boundaries

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Bounded primary-source literature review for the user's question about combining
packing space, grasp choice and robot motion feasibility. No implementation,
experimental run, safety-policy change or acceptance generation is authorized by
this note. The previous compatibility-bridge proposal is a useful engineering
direction, but its broad combination and bidirectional search are not novel claims.
Novelty remains a hypothesis requiring algorithm-level comparison and experiments.

## Closest primary sources

- Wang and Hauser, Stable Bin Packing of Non-convex 3D Objects with a Robot
  Manipulator, ICRA 2019: https://arxiv.org/abs/1812.04093 . Offline irregular-object
  packing with stability and robot-motion feasibility; do not describe it as the
  same unknown-arrival online problem.
- PPN-Pack, RA-L 2024: https://ieeexplore.ieee.org/abstract/document/10493124 .
  Author manuscript inspected at
  https://kwpoon.github.io/collections/2024_PPN_Pack/PPN-Pack_Placement_Proposal_Network_for_Efficient_Robotic_Bin_Packing.pdf .
  Learned compact-placement proposals prune packing search. Inspected algorithm
  validity checks containment/stability; this is not evidence of a complete
  grasp/joint-branch/side-aperture/retreat solver. Experiments include a five-item
  buffer; comparisons must respect our current-item-only information constraint.
- B4P, 2025: https://arxiv.org/html/2504.04598v2 . Simultaneous grasp and motion
  planning for placement into a region, parallel bidirectional forests and path
  repair. Strong overlap with compatible grasp/placement branch search; not merely
  motion to a single fixed goal. Inspected formulation does not optimize a long
  online packing sequence's density. Venue not independently established here.
- CoPack preprint, 2025: https://arxiv.org/html/2511.19932v1 . Equations 4--6 and
  the action-space section explicitly couple picking and placement through path
  existence and prune EMS proposals with this relation. Central contribution is
  physical simulation/domain randomization and real deployment feedback for
  stability. Its existential feasibility formulation does not, by itself, prove
  an efficient full-arm compatibility solver comparable to ours.
- STEP, 2026: https://arxiv.org/html/2603.07800v1 and
  https://step-packing.github.io/ . Preference-conditioned space/time online
  packing with grasp-face selection and handling-time costs. Includes buffer-one
  experiments and real-robot experiments in the paper; do not label it purely
  buffered or simulation-only. Project lists ICRA 2026 acceptance.
- Perception-constrained joint optimization of 3D railcar loading and executable
  loading paths via deep reinforcement learning, published 2026-11-02:
  https://link.springer.com/article/10.1007/s44163-026-02659-1 . Section 5.1 feeds
  candidate path feasibility into action masks and path cost into the policy,
  updating obstacles after placement. This overlaps packing--motion feedback;
  remaining-cargo selection differs from our fixed-order current-item setting.
  Method description is verified, not independent reproduction of its claims.

Additional primary leads: GOMP, https://arxiv.org/abs/2003.02401 (grasp--motion
optimization for bin picking); uncertain perception/regrasp/placement,
https://pmc.ncbi.nlm.nih.gov/articles/PMC8022832/ ; ICMA 2026 suction-gripper
constraint-aware online depalletizing/packing,
https://ieeexplore.ieee.org/abstract/document/11647524 (publisher abstract only,
full method not qualified in this review). Generic uncertainty-aware planning,
reachability masking, EMS filtering and grasp--motion joint search are not new.

## Candidate research contribution, not an established novelty claim

Focus on efficient, incrementally maintained manipulation-conditioned placement
regions for strict online loading through a constrained aperture. A region's
meaning must bind current measured grasp, payload, diverse IK branches, loaded
entry/release and unloaded retreat to the current scene. Pose Atlas samples are
proposals, not full-motion certificates. New geometry invalidates dependent
certificates; timeouts cannot become impossibility labels.

An actual contribution would require a new representation/factorization or search
rule that reduces expensive oracle calls while preserving useful placements, and
a demonstrated effect on completed packing quality. Incremental caching, sparse
graphs, lazy validation and future-access heuristics already have broader planning
precedents; naming or combining them is not sufficient. Preserving future robot
access is a research objective, not a proven gap in all prior work, and cannot use
future box dimensions unavailable to the online policy.

## Evidence needed before a paper-level claim

1. Formalize current-item-only information, placement/grasp/configuration/route
   variables, uncertainty assumptions, support and phase-specific motion checks.
   State bounded-search incompleteness rather than claim global optimality.
2. Compare sequential EP/EMS plus the same planner, Atlas-filtered proposals,
   a B4P-style joint grasp/placement-motion baseline adapted fairly to the same
   placement objective, and the proposed method. Disclose adaptations. Add a
   placement-learning baseline if claiming superiority to learned proposals.
3. Ablate the claimed new bridge, incremental updates and layout objective
   separately. Fix safety envelopes, sensing inputs, hardware and compute budget;
   include offline preprocessing/training and online maintenance costs.
4. Measure executed count/volume, first valid full-chain plan time, total planning
   and execution time, expensive calls, timeouts, false pruning of known feasible
   witnesses, execution/retreat failures and stopping reasons. Report censored
   timeouts separately from successful-call percentiles.
5. Use held-out dimensions/sequences and multiple cell geometries/arm placements;
   repeat stochastic planning under declared aggregation. Only claim physical
   robustness with relevant real-robot/noise evidence. Historical few-seed results
   identify mechanisms but do not establish general superiority.

## Pointers

- `docs/agents/reviews/2026-11-28_2223_robot-aware-online-packing.md`
- Base discussion commit: `23a936ebc5086ab015e82ec9e061388675054522`

## Follow-up: perception-to-execution integrated systems

The user specifically asks whether complete perception--packing decision--motion
execution systems already exist. Yes; distinguish integrated closed-loop systems
from a single learned pixels-to-actions policy. The former is established and
cannot be claimed as our first contribution.

- Wang and Hauser, Dense Robotic Packing of Irregular and Novel 3D Objects,
  TRO (2021 early publication / 2022 volume):
  https://motion.cs.illinois.edu/papers/TRO2021-Wang-DenseRoboticPacking-preprint.pdf .
  Primary project page https://motion.cs.illinois.edu/packing/index.html explicitly
  describes acquiring 3D models, optimizing placements, robot execution and error
  correction. Paper describes vision-based placement-error measurement/replanning
  and conservative planning. This is not evidence of our strict online unknown
  item stream or side-aperture ULD setting.
- Xiong et al., Towards reliable robot packing system based on deep reinforcement
  learning (2023): https://www.sciencedirect.com/science/article/pii/S1474034623001568 .
  Publisher-indexed abstract/conclusion describe online immediate packing of picked
  variable-size items without information on unpicked items, a vision module,
  DRL packing and an uncertainty-aware motion primitive. Direct full-page fetch
  returned 403; arbitrary full-arm joint trajectory search is not established by
  the inspected excerpts. Do not equate a primitive with our general motion search.
- Cao and Xiao, Dynamic Dense Packing of Unknown Objects Based on Perception,
  TASE 23, 9910--9924, published 2026-05-11:
  https://doi.org/10.1109/TASE.2026.3691769 . Publisher abstract/Note to Practitioners
  explicitly cover continuously arriving unknown objects, online perception/model
  building, volumetric placement planning, robot pick/pack and force/torque pose
  correction, with real experiments. Author publication list independently matches
  authors/title: https://users.wpi.edu/~jxiao2/publications.html . Full methods not
  inspected; no claim about exact ULD/6-DOF/retreat equivalence or comparative rate.

Prioritize these integrated systems alongside B4P/CoPack when assessing novelty.
Remaining research hypothesis is an efficient manipulation-conditioned placement
representation under the actual constrained cell, not merely connecting sensing,
decision and execution. No product edits or new tests in this follow-up.
