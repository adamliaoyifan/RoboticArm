# 2026-10-16 -- Placement and motion feasibility discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Recommended goal-driven joint placement/grasp/motion candidate search: legal
support poses, grasp-dependent tool targets, multiple IK branches, collision
checks, local insertion and post-release retreat, then global transport
connections. Deep/low preferences rank feasible solutions; they cannot
substitute for motion feasibility. Preserve both low-first and deep-first
priority semantics explicitly rather than assuming they are equivalent.

Rigid-link kinematics are already the appropriate IK abstraction. Thick,
conservative capsules/convex envelopes can accelerate broad screening;
zero-thickness links cannot certify collision freedom. Envelope collisions
need refinement before rejecting a candidate. Precise final validation must
include tooling, sensors, attached payload, dynamic occupancy, and the
release/retreat scene transition. Cache IK seeds and static reachability,
not stale dynamic-scene collision verdicts. No speedup has been measured.

Static inspection at workspace HEAD
`a920f4bd0a1549447da059c5a62461d05095b35c` (working tree contains existing
changes): `_candidate_sort_key` ranks support layer low-first then depth
deep-first, whereas `_motion_rank_key` ranks reachable/marginal candidates
shallow-first within their bands. This is a source-level observation, not
evidence of which branch executed in a live run. The atlas adapter describes
itself as a coarse prior; atlas/IK success does not certify a complete path.
No implementation, simulation, training, or performance test was performed.

## Pointers

- `src/luggage_packing/luggage_packing/placement_solver.py`
- `src/luggage_packing/luggage_packing/placement_reachability.py`
- `docs/architecture/placement.md`
- `research/step-bpp-topk/docs/topk/JOINT_POLICY_RESEARCH.md`
- https://moveit.picknik.ai/humble/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html
- https://moveit.picknik.ai/main/doc/concepts/kinematics.html
