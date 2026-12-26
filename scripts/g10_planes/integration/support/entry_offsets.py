"""Offline +H contact hypotheses for an unchanged, directed placement target."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import placement_rotation
from luggage_description.suction_contact_model import ContactModel
from luggage_planning.motion.offline_ik import Urdf, refine_to_pose
from luggage_planning.placement_prior.contracts import Transform

from .entry_reach import ReachBatch, ReachModel, release_reach, tool_reach
from .held_scene import known_geometry


MAX_POINTS = 10
SEEDS_PER_POINT = 3
POSITION_M = 1e-5
ANGLE_RAD = 1e-5


@dataclass(frozen=True)
class ReleaseWitness:
    index: int
    joints: tuple
    position_error_m: float
    angle_error_rad: float


@dataclass(frozen=True)
class OffsetStudy:
    """Rows refer to the same box centre. A witness only certifies FK at release."""
    target: Transform
    offsets_wd_m: np.ndarray
    reach: ReachBatch
    attempts: int
    witness: ReleaseWitness | None

    def summary(self):
        indices = np.flatnonzero(~self.reach.excluded)
        radii = np.linalg.norm(self.offsets_wd_m[indices], axis=1)
        witness = self.witness

        def mm(index):
            return (1000 * self.offsets_wd_m[index]).round(6).tolist()

        return dict(scope='pre_pick_hypothesis', execution_permit=False,
                    sampled=len(self.offsets_wd_m), not_excluded=len(indices),
                    retained_by_radius_mm={str(r): int(np.sum(radii <= r/1000 + 1e-12))
                                           for r in (0, 20, 40, 60)},
                    nearest_grid_not_excluded_mm=mm(indices[0]) if len(indices) else None,
                    witness_mm=mm(witness.index) if witness else None,
                    sampled_ik=('release_only' if witness else
                                'unresolved' if len(indices) else 'not_attempted'),
                    ik_trials=self.attempts)


def offset_grid(wdh, contact: ContactModel):
    """Sample the ideal original top face in increasing (radius, W, D) order."""
    size = np.asarray(wdh, dtype=float)
    if size.shape != (3,) or not np.isfinite(size).all() or (size <= 0).any():
        raise ValueError('INVALID_BOX_SIZE')
    margin = size[:2] / 2 - contact.footprint_half_xy_m - contact.boundary_margin_m
    step = contact.candidate_grid_m
    if (margin < -1e-12).any():
        raise ValueError('NO_CONTACT_FOOTPRINT')
    nw, nd = np.floor((margin + 1e-12) / step).astype(int)
    cells = np.mgrid[-nw:nw+1, -nd:nd+1].reshape(2, -1).T
    order = np.argsort((cells**2).sum(axis=1), kind='stable')
    return cells[order] * step


def _witness(urdf, path, index, reach, seed):
    xyz = reach.tool_xyz_m[index]
    rotation = Rotation.from_quat(reach.tool_quaternion_xyzw)
    q, _ = refine_to_pose(urdf, path, xyz, rotation.as_quat(), seed,
                          pos_tol=POSITION_M, rot_tol=ANGLE_RAD)
    if q is None:
        return None
    low, high = np.array(urdf.joint_limits()).T
    actual = urdf.tcp(q, path)
    position = np.linalg.norm(actual[:3, 3] - xyz)
    angle = (Rotation.from_matrix(actual[:3, :3]).inv() * rotation).magnitude()
    if not (np.all(low <= q) and np.all(q <= high)
            and position <= POSITION_M and angle <= ANGLE_RAD):
        raise ValueError('INVALID_RELEASE_WITNESS')
    return ReleaseWitness(int(index), tuple(q), float(position), float(angle))


def study_pre_pick(urdf: Urdf, world_from_container: Transform, target: Transform,
                   wdh, contact: ContactModel, seeds, *, held_tcp_from_box=None) -> OffsetStudy:
    """Explore an ideal CAD grid only before attachment, never change a held load."""
    if held_tcp_from_box is not None:
        raise ValueError('ATTACHMENT_ALREADY_FIXED')
    seeds = np.asarray(seeds, dtype=float)
    if seeds.shape != (SEEDS_PER_POINT, 6) or not np.isfinite(seeds).all():
        raise ValueError('INVALID_OFFSET_SEEDS')
    offsets = offset_grid(wdh, contact)
    rotation = placement_rotation(target.quaternion_xyzw)
    model = ReachModel.from_urdf(urdf)
    if model is None:
        raise ValueError('UNSUPPORTED_OFFSET_MODEL')
    geometry = known_geometry(wdh)
    tcp_from_box = Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)
    center = release_reach(model, world_from_container, rotation, wdh, tcp_from_box,
                           [target.translation])
    axes = Rotation.from_quat(world_from_container.compose(target).quaternion_xyzw).as_matrix()
    xyz = center.tool_xyz_m + offsets @ axes[:, :2].T
    reach = tool_reach(model, xyz, center.tool_quaternion_xyzw)
    path = urdf.path_to(contact.contact_frame)
    attempts = 0
    for index in np.flatnonzero(~reach.excluded)[:MAX_POINTS]:
        for seed in seeds:
            attempts += 1
            witness = _witness(urdf, path, index, reach, seed)
            if witness:
                return OffsetStudy(target, offsets, reach, attempts, witness)
    return OffsetStudy(target, offsets, reach, attempts, None)
