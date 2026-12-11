"""Necessary carried-payload target checks against the submitted scene.

This is a one-sided rejection proof, never a collision-free or IK certificate.
Only full scenes and world-frame BOX primitives are interpreted. Unsupported
objects/frames stay for the native checker. No result is cached: publisher IDs,
Atlas hints and finite native search outcomes cannot authorize a reused veto.
"""
from collections import Counter
from .tool_arm_acm_policy import validate_tool_arm_acm
from dataclasses import asdict, dataclass
import math

import numpy as np


LOCAL_PAYLOAD_ID = 'prior-local-box'
# grasp_local_check_node.cpp::solve accepts these maximum TCP residuals.
# The inner proof box below accounts for every pose inside those tolerances;
# it does not change the submitted payload, scene, safety margin or IK target.
NATIVE_POSITION_TOLERANCE_M = 1e-4
NATIVE_ORIENTATION_TOLERANCE_RAD = 1e-3
from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
STRICT_OVERLAP_EPSILON_M = PENETRATION_TOLERANCE_M


@dataclass(frozen=True)
class TargetCollision:
    phase: str
    object_id: str
    primitive_index: int
    sat_margin_m: float
    payload_inset_m: float


@dataclass(frozen=True)
class TargetGeometryResult:
    collisions: tuple = ()
    checked_boxes: int = 0
    deferred_objects: int = 0
    reason: str = 'NO_PROVEN_TARGET_COLLISION'

    @property
    def rejected(self):
        return bool(self.collisions)

    def record(self):
        return asdict(self)


def _pose(value, *, legacy_object_pose=False):
    xyz = np.array((value.position.x, value.position.y, value.position.z), dtype=float)
    q = np.array((value.orientation.x, value.orientation.y,
                  value.orientation.z, value.orientation.w), dtype=float)
    if legacy_object_pose and not np.any(xyz) and not np.any(q):
        # Older CollisionObject writers store all placement in primitive_poses.
        q[3] = 1.
    if not np.isfinite(xyz).all() or not np.isfinite(q).all() or abs(q @ q - 1.) > 1e-6:
        raise ValueError('finite rigid pose required')
    q /= np.linalg.norm(q)
    x, y, z, w = q
    rotation = np.array(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                         (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                         (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))))
    return xyz, rotation


def _dimensions(values):
    dimensions = np.asarray(values, dtype=float)
    if dimensions.shape != (3,) or not np.isfinite(dimensions).all() or np.any(dimensions <= 0):
        raise ValueError('three finite positive dimensions required')
    return dimensions


def _acm_allows(acm, other):
    """Defer ambiguous/malformed ACM data; explicit symmetric entries win.

    Conflicting defaults are deliberately treated as permissive here. The
    native consumer resolves them; this partial checker needs no rejection
    from an ambiguous permission. Native always permits the suction panel.
    """
    if other == 'suction_panel':
        return True
    names = list(acm.entry_names)
    defaults = list(acm.default_entry_names)
    if (len(names) != len(set(names)) or len(acm.entry_values) != len(names)
            or any(len(row.enabled) != len(names) for row in acm.entry_values)
            or len(defaults) != len(set(defaults))
            or len(defaults) != len(acm.default_entry_values)):
        return True
    if LOCAL_PAYLOAD_ID in names and other in names:
        a, b = names.index(LOCAL_PAYLOAD_ID), names.index(other)
        return bool(acm.entry_values[a].enabled[b] or acm.entry_values[b].enabled[a])
    return any(value for name, value in zip(defaults, acm.default_entry_values)
               if name in (LOCAL_PAYLOAD_ID, other))


def _overlap(left, left_half, right, right_half, *, left_extent=None, right_extent=None):
    """Minimum normalized 15-axis OBB SAT overlap, not FCL contact depth."""
    left_xyz, left_rotation = left
    right_xyz, right_rotation = right
    delta = right_xyz - left_xyz
    # Optional extents come from these exact frozen rotations/half sizes.
    # Keep the broad-phase arithmetic and strict boundary comparison unchanged.
    if left_extent is None:
        left_extent = np.abs(left_rotation) @ left_half
    if right_extent is None:
        right_extent = np.abs(right_rotation) @ right_half
    if np.any(np.abs(delta) >= left_extent + right_extent):
        return 0.
    axes = np.concatenate((left_rotation.T, right_rotation.T,
        np.cross(left_rotation.T[:, None, :], right_rotation.T[None, :, :]).reshape(9, 3)))
    lengths = np.linalg.norm(axes, axis=1)
    axes = axes[lengths > 1e-12] / lengths[lengths > 1e-12, None]
    return float(np.min(np.abs(axes @ left_rotation) @ left_half
                        + np.abs(axes @ right_rotation) @ right_half - np.abs(axes @ delta)))


def prefilter_place_targets(query, *, scene_index=None):
    """Reject only proven collisions at this binding's required place targets.

    Entry is world_from_tool * inverse(box_from_tcp); release is the actual
    submitted envelope pose. Both phases carry the payload. A box inset by
    the maximum displacement of any payload point under native TCP residuals
    is contained in every native-acceptable payload pose. Its strict overlap
    therefore cannot reject a merely near-touching, acceptable native pose.
    Unsupported geometry never makes the result a full-scene clearance claim.
    """
    scene = query.scene
    if scene_index is None or hasattr(scene, 'allowed_collision_matrix'):
        validate_tool_arm_acm(scene.allowed_collision_matrix)
    elif not isinstance(scene_index, TargetSceneIndex):
        raise ValueError('VALIDATED_TARGET_SCENE_INDEX_REQUIRED')
    # Bound-only queries carry geometry fields, not a second scene. Their
    # request-owned TargetSceneIndex validated the full ACM on construction.
    if scene.is_diff or scene.robot_state.is_diff or scene.robot_state.attached_collision_objects:
        return TargetGeometryResult(reason='TARGET_GEOMETRY_REQUIRES_FULL_UNLOADED_SCENE')
    try:
        dimensions = _dimensions(query.box_wdh)
        box_from_tcp_xyz, box_from_tcp_rotation = _pose(query.box_from_tcp)
        entry_xyz, entry_rotation = _pose(query.place_entry_world)
        release = _pose(query.place_box_world)
        entry_box_rotation = entry_rotation @ box_from_tcp_rotation.T
        entry = (entry_xyz - entry_box_rotation @ box_from_tcp_xyz, entry_box_rotation)
    except (ValueError, TypeError, AttributeError):
        return TargetGeometryResult(reason='TARGET_GEOMETRY_UNSUPPORTED_INPUT')
    # In box axes, TCP is box_from_tcp.translation. All points are at most
    # this radius from TCP, including the inner box used in the proof.
    radius = float(np.linalg.norm(np.abs(box_from_tcp_xyz) + dimensions / 2))
    inset = NATIVE_POSITION_TOLERANCE_M + 2 * radius * math.sin(NATIVE_ORIENTATION_TOLERANCE_RAD / 2)
    proof_half = dimensions / 2 - inset
    if np.any(proof_half <= 0):
        return TargetGeometryResult(reason='TARGET_GEOMETRY_TOLERANCE_CORE_EMPTY')
    indexed = scene_index if scene_index is not None else TargetSceneIndex(scene)
    collisions = []
    targets = tuple((phase, target, np.abs(target[1]) @ proof_half)
                    for phase, target in (('place_release', release), ('place_entry', entry)))
    # Same centre-difference arithmetic as the scalar broad phase. Do not use
    # separately rounded min/max corners at nextafter-scale boundaries.
    hits = np.column_stack(tuple(~np.any(
        np.abs(indexed.world_centres - target[0]) >= target_extent + indexed.world_extents,
        axis=1) for _, target, target_extent in targets))
    for row in np.flatnonzero(np.any(hits, axis=1)):
        object_id, index, other, other_half = indexed.boxes[row]
        other_extent = indexed.world_extents[row]
        for phase_index, (phase, target, target_extent) in enumerate(targets):
            if not hits[row, phase_index]:
                continue
            margin = _overlap(target, proof_half, other, other_half,
                              left_extent=target_extent, right_extent=other_extent)
            if margin > STRICT_OVERLAP_EPSILON_M:
                collisions.append(TargetCollision(phase, object_id, index, margin, inset))
    checked, deferred = len(indexed.boxes), indexed.deferred
    return TargetGeometryResult(tuple(collisions), checked, deferred,
        'BOUND_PLACE_TARGET_COLLISION' if collisions else 'NO_PROVEN_TARGET_COLLISION')


class TargetSceneIndex:
    """Private read-only geometry derived from one normalized frozen scene.

    This is a one-sided necessary check, never collision validity. Its owner
    must replace the entire index when map, payload association or ACM changes.
    """
    def __init__(self, scene):
        validate_tool_arm_acm(scene.allowed_collision_matrix)
        identities = Counter(obj.id for obj in scene.world.collision_objects)
        boxes, deferred = [], 0
        for obj in scene.world.collision_objects:
            if (not obj.id or identities[obj.id] != 1 or obj.id == LOCAL_PAYLOAD_ID
                    or obj.header.frame_id not in ('world', '') or obj.operation != obj.ADD
                    or len(obj.primitives) != len(obj.primitive_poses)):
                deferred += 1
                continue
            if _acm_allows(scene.allowed_collision_matrix, obj.id):
                continue
            try:
                outer_xyz, outer_rotation = _pose(obj.pose, legacy_object_pose=True)
            except (ValueError, TypeError, AttributeError):
                deferred += 1
                continue
            unsupported = bool(obj.meshes or obj.planes)
            for index, (shape, pose) in enumerate(zip(obj.primitives, obj.primitive_poses)):
                if shape.type != shape.BOX:
                    unsupported = True
                    continue
                try:
                    other_half = _dimensions(shape.dimensions) / 2
                    local_xyz, local_rotation = _pose(pose)
                except (ValueError, TypeError, AttributeError):
                    unsupported = True
                    continue
                other = (outer_xyz + outer_rotation @ local_xyz, outer_rotation @ local_rotation)
                for array in (*other, other_half):
                    array.setflags(write=False)
                boxes.append((obj.id, index, other, other_half))
            deferred += int(unsupported)
        self.boxes, self.deferred = tuple(boxes), deferred
        # Request-owned index: rebuild these with the scene, never reuse them
        # across scene/ACM changes. Preserve box order for collision evidence.
        # Store each extent only once; no tuple of per-obstacle arrays survives.
        self.world_centres = np.empty((len(self.boxes), 3), dtype=np.float64)
        self.world_extents = np.empty((len(self.boxes), 3), dtype=np.float64)
        for row, (_, _, other, half) in enumerate(self.boxes):
            self.world_centres[row] = other[0]
            self.world_extents[row] = np.abs(other[1]) @ half
        self.world_centres.setflags(write=False)
        self.world_extents.setflags(write=False)
