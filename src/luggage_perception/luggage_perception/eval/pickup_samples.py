"""Frozen five-frame fixture and independent scoring annotations for offline use."""
from dataclasses import dataclass
import hashlib
from itertools import combinations
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.sensor_extrinsics import CAMERA
from luggage_description.pickup_profile import resolve_pickup_profile
from luggage_perception.depth_deprojection import deproject_stride
from luggage_perception.dynamic_top_surface import DynamicTopConfig, estimate_dynamic_top_surface
from luggage_perception.instance_depth_component import isolate_depth_component
from luggage_perception.pickup_preview import PickupPreview
from luggage_perception.semantic_point_filter import CameraIntrinsics
from luggage_perception.top_support_estimator import compose_box_geometry, estimate_local_support


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class MeasurementRefused(ValueError):
    """Explicit component or top refusal in this acquisition."""


@dataclass(frozen=True)
class Capture:
    stamp_ns: int
    depth: np.ndarray
    mask: np.ndarray
    intrinsics: CameraIntrinsics
    transform: np.ndarray

    @property
    def stamp(self):
        sec, ns = divmod(self.stamp_ns, 10**9)
        return sec + ns * 1e-9

    def corrected(self, preview):
        return Capture(self.stamp_ns, preview.image(self.depth, self.intrinsics, CAMERA),
                       self.mask, self.intrinsics, self.transform @ preview.delta)

    def fit(self, require_yaw=True):
        component = isolate_depth_component(self.depth, mask=self.mask)
        if not component.ok:
            raise MeasurementRefused((self.stamp_ns, component.reason))
        top = estimate_dynamic_top_surface(
            self.depth, component.mask, self.intrinsics, self.transform,
            stamp=self.stamp, frame='world', instance_region=self.mask,
            config=DynamicTopConfig(normal_tol_deg=20.))
        if top.reason != 'ok' or (require_yaw and not top.yaw_valid):
            raise MeasurementRefused((self.stamp_ns, top.reason, top.yaw_valid))
        return component, top

    def points(self):
        camera, _ = deproject_stride(self.depth, self.intrinsics)
        return camera @ self.transform[:3, :3].T + self.transform[:3, 3]

    def project(self, world):
        cam = (world - self.transform[:3, 3]) @ self.transform[:3, :3]
        if np.any(cam[..., 2] <= 0):
            raise ValueError('projection behind camera')
        k = self.intrinsics
        return cam[..., :2] / cam[..., 2:] * (k.fx, k.fy) + (k.cx, k.cy)

    def box(self, top):
        support = estimate_local_support(self.points(), top, None)
        geometry = compose_box_geometry(top, support)
        if not geometry.height_valid:
            raise ValueError((self.stamp_ns, geometry.reason))
        return geometry

    def evaluate(self, evaluator, top):
        timing = {}
        evaluator.update(self.depth, self.intrinsics, self.transform, top,
                         instance_region=self.mask, stamp=self.stamp, frame_id='world',
                         instance_id='replay', generation=1, timing=timing,
                         capture_observed_domain=True, acquisition_stamp_ns=self.stamp_ns,
                         optical_frame_id=CAMERA, region_source='instance_mask')
        result = evaluator.copy_output()
        if not result.ok or result.observed_top_domain is None:
            raise ValueError((self.stamp_ns, result.reason, 'missing measured domain'))
        return result, timing


def read_capture(path, stamp, digest):
    if sha(path) != digest:
        raise ValueError(f'input digest mismatch: {path}')
    with np.load(path, allow_pickle=False) as data:
        depth, mask, k, transform = (data[name] for name in ('depth', 'mask', 'K', 'mat'))
    if mask.dtype != np.bool_ or mask.shape != depth.shape or transform.shape != (4, 4):
        raise ValueError('invalid acquisition arrays')
    for value in (depth, mask, transform):
        value.setflags(write=False)
    intrinsics = CameraIntrinsics(k[0], k[4], k[2], k[5], depth.shape[1], depth.shape[0])
    return Capture(stamp, depth, mask, intrinsics, transform)


PIN = '51f939d87dee5df5b0c0e065686e090575d7edde19ac3ca0e5f697f195ad6205'
P01_POLYGON = ((247, 207), (350, 211), (348, 278), (245, 275))


def load_inputs(root):
    pin = Path(os.environ['G10_PIN'])
    folder = Path(os.environ['G10_FIVE'])
    if sha(pin) != PIN:
        raise ValueError('acquisition manifest does not match P01 annotations')
    spec = json.loads(pin.read_bytes())
    for row in spec['frames']:
        row['P01_flat_pixels'] = P01_POLYGON
    stamps = [row['stamp_ns'] for row in spec['frames']]
    if len(set(stamps)) != 5 or stamps != sorted(set(stamps)):
        raise ValueError('need five distinct ordered acquisition keys')
    frames = [read_capture(folder / f"input-{row['stamp_ns']}.npz", row['stamp_ns'], row['sha256'])
              for row in spec['frames']]
    camera = root / 'deployment_ws/config/g10_camera_preview.yaml'
    device = root / 'src/luggage_description/config/suction_contact_model.yaml'
    if sha(camera) != spec['profile_file_sha256'] or sha(device) != spec['model_sha256']:
        raise ValueError('capture configuration changed')
    profile = profile_for(root, 'g10', camera_file=camera, camera_sha256=spec['profile_sha256'])
    preview = PickupPreview(profile.camera)
    spec['policies'] = {name: profile_for(root, name).as_dict()
                        for name in ('strict', 'dynamic', 'g4', 'g10')}
    return spec, frames, preview


def profile_for(root, scene, **kwargs):
    suction = root / 'deployment_ws/config/g10_suction.yaml' if scene in ('g4', 'g10') else ''
    return resolve_pickup_profile(
        root / 'src/luggage_description/config/suction_contact_model.yaml',
        scene=scene, environment='replay', suction_file=suction, **kwargs)


def model_for(root, scene):
    return profile_for(root, scene).model


def geometry_poses(capture, top, box):
    normal = np.asarray(top.plane_basis[2])
    u = np.asarray(top.plane_basis[0])
    contact = np.column_stack((u, -np.cross(normal, u), -normal))
    center = np.r_[top.center_xy, top.top_z]
    x, y = np.rint(capture.project(center)).astype(int)
    if not (0 <= x < capture.depth.shape[1] and 0 <= y < capture.depth.shape[0]
            and capture.mask[y, x] and capture.depth[y, x] > 0 and top.winning_patch_mask[y, x]):
        raise ValueError('unobserved top centre')
    return dict(pick_pose=dict(reference='box_center', position_m=box.center_xyz.tolist(),
                               quaternion_xyzw=Rotation.from_euler('z', top.yaw).as_quat().tolist()),
                contact_preview=dict(reference='suction_contact_frame', position_m=center.tolist(),
                                     quaternion_xyzw=Rotation.from_matrix(contact).as_quat().tolist()))


def spread(frames, key, limits):
    if len(frames) != 5 or len({f['stamp_ns'] for f in frames}) != 5:
        raise ValueError('five distinct pose measurements required')
    names = {'max_pairwise_xy_mm', 'max_pairwise_z_mm'}
    if set(limits) != names or any(type(x) not in (int, float) or not np.isfinite(x) or x <= 0
                                  for x in limits.values()):
        raise ValueError('invalid scoring limits')
    pairs = np.array([np.subtract(a[key]['position_m'], b[key]['position_m'])
                      for a, b in combinations(frames, 2)]) * 1000.
    if pairs.shape != (10, 3) or not np.isfinite(pairs).all():
        raise ValueError('invalid world positions')
    xy = np.linalg.norm(pairs[:, :2], axis=1).max()
    z = np.abs(pairs[:, 2]).max()
    if xy > limits['max_pairwise_xy_mm'] or z > limits['max_pairwise_z_mm']:
        raise ValueError((key, xy, z, 'outside limits'))
    return dict(pairs=len(pairs), max_xy_mm=xy, max_z_mm=z)
