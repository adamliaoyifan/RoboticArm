# 2026-11-28 -- Agreed online packing orientation, contact and skip requirements

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User clarified the terminal problem and confirmed physical skip handling. These
requirements supersede the unresolved skip choice in the preceding modeling note.
This is a design decision record, not implementation, a safety-threshold change,
or a runnable acceptance contract.

## Confirmed requirements

- Reserve all six cuboid dimension permutations in the initial architecture.
  A configurable allowed subset selects which may be proposed. Per-item measured
  contact, support, orientation restrictions and motion feasibility further filter
  that subset; enabling an orientation never certifies it. Carry the exact physical
  rotation separately from the permutation ID and the grasp identity.
- Settled axis-aligned box interiors must not penetrate other cargo or the true
  ULD boundary. Legitimate contacts are permitted. Actual sensors, mounts, gripper,
  arm and carried cargo must be checked through aperture entry and retreat, with
  self collision. Interim rotation requires oriented/swept geometry; final AABBs
  do not authorize intermediate motion. Contact permission is pair/phase-specific,
  not a global allowance for grazing walls or cargo. Existing margins remain until
  their policy is explicitly changed and qualified.
- Both achieved loaded count and actual loaded-volume utilization are primary
  reported outcomes. Compactness, fragmentation, opening/future route access,
  suitable floor/deep placements, computation time and low unstable stacking are
  desired objectives. Extreme points remain a candidate-generation mechanism,
  not a mandatory placement preference or feasibility proof.
- Skip is allowed. Before grasp, upstream feeding removes the item. After grasp,
  robot first safely returns and releases it. Advance only after the relevant
  physical completion/clearance is confirmed. An unsafe/unavailable return is a
  fault stop/retention condition, not permission to silently drop or advance.
- Skipped items are processed but never loaded. Keep skip reason and search scope;
  timeout does not prove infeasibility. Do not proactively reject feasible large
  items to optimize counts unless later explicitly authorized. Future sequence
  remains hidden from the online policy.

## Proposed integrated solver

Use one bounded request-local search over placement, permitted orientation,
measured grasp, joint branch and route. EP, EMS and manipulation-derived proposals
run together from the first box; retain interior fallback coverage because useful
kinematic solutions need not lie on a geometric boundary. Compare layouts only
after hard containment/nonpenetration/support and full-chain feasibility gates.

Separate search priority from layout quality. Search priority may use measured
check cost, retained progress and compatibility hints, but cannot turn timeout or
missing Atlas samples into geometric impossibility. Retain certified incumbents;
further expansion may improve the declared current-box objective but cannot prove
future online optimality. Multiobjective candidate retention can preserve layout/
effort diversity; final selection still requires a declared deterministic policy.

Heuristics guide bounded computation; stability comes from independent qualified
constraints and physical confirmation, not from the algorithm name. A new solver
may use optimization over a finite candidate set, but discrete optimality there
does not imply continuous/global packing optimality. Do not introduce heavy RL or
a monolithic optimizer solely to eliminate the word heuristic.

For a fixed current box, all successful placements add the same nominal box
volume and count. Their distinction is future usable shape/manipulability and
cost, not immediate utilization gain. Any future-opportunity surrogate must name
its reference domain and avoid future-size-distribution leakage. EMS overlap must
not be double-counted as free volume. Low height is a preference; stability and
load support remain constraints with measured or explicitly assumed mass/CoM.

## Required output semantics

Each item returns LOADED, SKIPPED or FAULT/BLOCKED with its box/acquisition/scene
identity, selected rotation and grasp if any, target and measured settled pose,
reason, attempts and wall-clock stage times. Sim time is separately labeled.
Report presented/processed/loaded/skipped counts, loaded volume, hull/domain
denominators, completion failures and stop cause. Fixed finite sequences or item
limits bound a capacity campaign; repeated skips are not a full-bin certificate.

## Pointers

- `docs/agents/reviews/2026-11-28_2307_online-packing-terminal-model.md`
- `docs/agents/reviews/2026-11-28_2250_joint-search-architecture-readiness.md`
- `docs/architecture/placement.md`
- `docs/architecture/container_geometry.md`
- Joint grasp/motion precedent: https://arxiv.org/abs/2504.04598
