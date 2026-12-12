"""Joint-stamped synthetic sensors. Only renderers have access to rigid bodies."""
from dataclasses import dataclass
import math

import numpy as np

from ..render import Frame, FLOOR_XY_MM, first_returns, _box_entry


LIDAR = 'livox_frame'
DEPTH = 'camera_depth_optical_frame'


@dataclass(frozen=True)
class Exposure:
    request_id: str
    map_generation: int
    stamp_ns: int
    joint_stamp_ns: int
    joints_rad: tuple
    frame_id: str = LIDAR

    def __post_init__(self):
        object.__setattr__(self, 'joints_rad', tuple(self.joints_rad))
        if not self.request_id or type(self.map_generation) is not int or self.map_generation < 0:
            raise ValueError('INVALID_SENSOR_ROUTE')
        if (type(self.stamp_ns) is not int or self.stamp_ns <= 0
                or self.stamp_ns != self.joint_stamp_ns):
            raise ValueError('STALE_SENSOR_TF')
        if len(self.joints_rad) != 6 or not np.isfinite(self.joints_rad).all():
            raise ValueError('INVALID_SENSOR_JOINTS')

    def transform(self, model, reference_from_base, frame_id):
        if self.frame_id != frame_id or frame_id not in (LIDAR, DEPTH):
            raise ValueError('WRONG_SENSOR_FRAME')
        pose = reference_from_base @ model.fk(self.joints_rad)[frame_id]
        rotation = pose[:3, :3]
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or not np.allclose(pose[3], [0., 0., 0., 1.])
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or np.linalg.det(rotation) <= 0):
            raise ValueError('INVALID_SENSOR_TF')
        return pose


@dataclass(frozen=True)
class LidarFrame(Frame):
    exposure: Exposure


def validate_scan(frames):
    if not frames:
        raise ValueError('MISSING_LIDAR')
    first = frames[0].exposure
    previous = 0
    for frame in frames:
        exp = frame.exposure
        if (exp.request_id != first.request_id or exp.map_generation != first.map_generation
                or exp.frame_id != LIDAR or frame.stamp_ns != exp.stamp_ns
                or frame.stamp_ns <= previous):
            raise ValueError('LIDAR_ROUTE_MISMATCH')
        if not len(frame.points_um):
            raise ValueError('NO_LIDAR_ECHO')
        previous = frame.stamp_ns


def render_lidar(exposure, model, container_from_base, world, *, released, max_range_m=np.inf):
    """N4 directed scan pattern projected into the moving Livox optical frame."""
    pose = exposure.transform(model, container_from_base, LIDAR)
    axes, origin = pose[:3, :3], pose[:3, 3]
    floor_z_container = -world.planes[0, 3]
    targets = np.column_stack((FLOOR_XY_MM / 1000., np.full(len(FLOOR_XY_MM), floor_z_container)))
    beams_optical = (targets - origin) @ axes
    boxes = world.settled if released else world.before
    xyz, terminal = first_returns(origin, beams_optical @ axes.T, world.planes, boxes,
                                   world.dimensions[:len(boxes)], max_range_m=max_range_m)
    # Quantize in the sampled sensor frame, then project into the axes expected
    # by the N4 observer. A miss never contributes a free-space ray.
    local_um = np.rint(xyz @ axes)
    returns = np.rint(local_um @ axes.T).astype(np.int32)
    return LidarFrame(exposure.stamp_ns, tuple(origin), returns, terminal, exposure)


@dataclass(frozen=True)
class Intrinsics:
    """D555 synthetic aligned stream from the deployed camera xacro."""
    width: int = 640
    height: int = 360
    horizontal_fov: float = 1.56005

    @property
    def fx(self):
        return .5 * self.width / math.tan(.5 * self.horizontal_fov)

    @property
    def fy(self):
        return self.fx

    @property
    def cx(self):
        return (self.width - 1) / 2

    @property
    def cy(self):
        return (self.height - 1) / 2

    def rays(self):
        v, u = np.indices((self.height, self.width))
        return np.stack(((u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(v)), axis=-1)


@dataclass(frozen=True)
class RGBD:
    exposure: Exposure
    rgb_stamp_ns: int
    rgb: np.ndarray
    depth_mm: np.ndarray
    camera: Intrinsics


def render_rgbd(exposure, model, world_from_base, surfaces, *, camera=Intrinsics()):
    """Pinhole RGB-D. Surface materials stay inside the renderer, with no label channel."""
    optical = exposure.transform(model, world_from_base, DEPTH)
    rays = camera.rays().reshape(-1, 3) @ optical[:3, :3].T
    depth = np.full(len(rays), np.inf)
    color = np.zeros((len(rays), 3), np.uint8)
    for pose, size, albedo in surfaces:
        hit = _box_entry(optical[:3, 3], rays, np.asarray(pose), np.asarray(size))
        nearer = hit < depth
        color[nearer] = albedo
        depth[nearer] = hit[nearer]
    missing = (depth < .26) | (depth > 3.)
    depth[missing] = 0.
    color[missing] = 0
    shape = (camera.height, camera.width)
    return RGBD(exposure, exposure.stamp_ns, color.reshape(*shape, 3),
                np.rint(depth.reshape(shape) * 1000.).astype(np.uint16), camera)
