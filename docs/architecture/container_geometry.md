# Container Geometry

Container usable space is defined by one ROS-free geometry authority:
`luggage_description.container_geometry`.

The current non-box geometry is the convex seven-face inner hull from the
active scene configuration (default `scene_tf_deploy_update.yaml`): an
axis-aligned cuboid with the lower `positive_y` triangular
prism removed. A missing chamfer describes a cuboid fallback. Arbitrary meshes,
non-convex hulls, and platform tilt are out of scope for this contract.

Hard rules:

- Online algorithms, offline replay, reachability, utilization metrics, and
  evidence denominators must use the normalized descriptor and
  `geometry_hash` from the kernel.
- AABB storage is allowed only for indexing, broad phase, and array allocation.
  Any reported usable, free, reachable, blocked, covered, or placeable volume
  must be clipped to the hull first. Offline EMS cuboids are AABB indexes of
  empty tiles; their reported free, regularity, and blocked-deep volumes use
  `aabb_intersection_volume`.
- Placement and motion feasibility use the complete oriented payload box or
  swept box. Center-point checks are insufficient.
- Hull filtering happens before ranking, retention, `top_n`, or
  first-feasible selection.
- Missing, invalid, unsupported, or mismatched geometry fails closed. Silent
  fallback from seven-face geometry to legacy `inner_size` is forbidden.
- Eval or Gazebo truth may establish reference numerators, but it must not feed
  online geometry or usable-space denominators through a second API.

The kernel stays importable under plain Python with no ROS, TF, Gazebo, or
message imports. ROS nodes and adapters translate descriptors at the boundary.

## Internal structure

Non-convex ribs and other authoritative internal obstructions remain separate
from the convex usable hull. Their O-grid projection and evidence precedence
are specified in [observation_priors.md](observation_priors.md); do not shrink
the hull or copy simulator geometry to represent them.

## Identity propagation

Every artifact that describes the interior of the container names the hull it
was built for, so two independently-loaded scene configs cannot be joined
silently:

- `cargo_volume_mapper` stamps `geometry_hash` on `surface_map_2d`, on the
  commit ledger, and on `GetCargoMapStats`.
- `placement_planner` compares an incoming cargo map against its own kernel
  hash and rejects the map on mismatch or absence. It does not answer from the
  floor prior while a map it refused exists; that would be the silent fallback
  this document forbids.
- `ComputePlacement` carries `geometry_hash` in both directions. A non-empty
  request hash that differs from the planner hull fails closed.
- The floor prior is legal when no map has been published, but it is stamped
  with the planner hash and flagged as `floor_prior` in the result dump.

## Placement failure taxonomy

`ComputePlacement` returns a `reason_code` from a fixed set. Capacity claims
and planning infeasibility are different answers and must stay separable in
evidence:

| Code | Meaning |
|---|---|
| `INVALID_BOX_SIZE` | A requested dimension is not finite and positive. |
| `BOX_EXCEEDS_CONTAINER` | No candidate could be enumerated; the box exceeds the container at every allowed yaw. |
| `BIN_FULL` | Candidates were enumerated and none was capacity-feasible. |
| `PLACE_CANDIDATE_EXHAUSTED` | At least one candidate was capacity-feasible and was rejected by a policy or observation gate. |
| `CARGO_MAP_GEOMETRY_MISMATCH` | Geometry identity failed closed. |
| `DETECT_FULL_GEOMETRY_REQUIRED` | The detection carries no measured height. |
| `ATLAS_IDENTITY_UNVERIFIED` | The certification reachability atlas (`hash_policy: strict`) does not match the live scene file and URDF, or either hash is missing. Placement does not hard-reject or re-rank from that atlas. |

A candidate is capacity-feasible when no capacity gate rejected it. Capacity
gates are overlap with a placed box, top clearance, and hull containment.
Aperture, insertion corridor, unobserved support, and insufficient support
ratio are policy or observation gates: they reject a slot the container may
still have room for. Capacity gates are evaluated independently of the gate
that happens to fire first, and the capacity count is taken over every
enumerated candidate, not the retained `top_n` / `keep_rejected` subset.

Every tried candidate keeps its reason, so `BIN_FULL` remains falsifiable from
the dump alone.

A later occupancy-aware carry that cannot produce a collision-free path is
a motion/path reason (`PLACE_PLAN_*` or a dedicated path-infeasible code),
not `BIN_FULL` or `PLACE_CANDIDATE_EXHAUSTED`. See [placement.md](placement.md).

How candidates are enumerated, stacked on known support, and scored is
specified in [placement.md](placement.md). What may fill occupancy and box
size is [real_scenario.md](real_scenario.md): live perception plus hull/floor
priors, not catalog, Gazebo, or an unverified planned slot.

## Configured static box models

`pedestal.size` and `pickup_platform.size` are local XYZ dimensions of their
static boxes; origin is bottom centre. Source SDF files supply materials and
visual structure. Gazebo scene spawning binds those dimensions through
`luggage_gazebo.platform_model.platform_sdf`; upper-layer private collision scenes
use `luggage_description.configured_scene_models.configured_model`. Both preserve
bottom-centred visual and collision dimensions. They must not
load a template's obsolete dimensions while reporting configured dimensions.
Container meshes and their poses remain governed by the existing hull contract.
A model/helper/config change invalidates prior motion evidence.
