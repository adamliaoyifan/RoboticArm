"""N4 deterministic first returns. All poses are absolute in container_link."""

from dataclasses import dataclass

import numpy as np


# The synthetic LiDAR axes are parallel to the container axes at all three poses.
VIEWS = (
    (1_000_000_000, (.60, -.64, 1.45)),
    (6_300_000_000, (-.64, -.82, 1.27)),
    (7_300_000_000, (-.62, -.18, 1.37)),
)
# Exact integer lattice in mm before conversion to metres. X is the outer loop.
FLOOR_X_MM = (-640, 650, 5)
FLOOR_Y_MM = (-840, 500, 5)
FLOOR_XY_MM = np.mgrid[slice(*FLOOR_X_MM), slice(*FLOOR_Y_MM)].reshape(2, -1).T
UM_PER_M = 1_000_000


@dataclass(frozen=True)
class World:
    action: str
    planes: np.ndarray       # N3 inward unit normals and offsets, floor first.
    dimensions: np.ndarray   # Old boxes in trace order, then the newly placed box.
    before: np.ndarray       # Old boxes only, XYZ and XYZW.
    settled: np.ndarray      # All boxes after free release.


@dataclass(frozen=True)
class Frame:
    stamp_ns: int
    origin_container: tuple[float, float, float]
    points_um: np.ndarray    # int32 [return, xyz], relative to the LiDAR.
    structure_terminal: np.ndarray  # uint8 [return], 1 for hull, 0 for cargo.


def rotation(quaternion_xyzw):
    """Local-to-container matrix for a unit quaternion from a float32 trace."""
    norm = np.linalg.norm(quaternion_xyzw)
    if not np.isfinite(norm) or abs(norm - 1.) > 1e-5:
        raise ValueError("invalid pose quaternion")
    x, y, z, w = quaternion_xyzw / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def _box_entry(origin, direction, pose, size):
    """Intersect each ray with all three slabs in box axes."""
    axes = rotation(pose[3:])
    local = (origin - pose[:3]) @ axes
    half = size * .5
    if (abs(local) <= half).all():
        raise ValueError("LiDAR inside cargo")
    delta = np.einsum("ij,jk->ik", direction, axes)
    parallel = abs(delta) < 1e-12
    outside = np.any(parallel & (abs(local) > half), axis=1)
    divisor = np.where(parallel, 1., delta)
    a, b = (-half - local) / divisor, (half - local) / divisor
    enter = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
    leave = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
    return np.where(~outside & (enter > 0) & (enter <= leave), enter, np.inf)


def first_returns(origin_container, beams, planes, poses, dimensions, *, max_range_m=np.inf):
    """Return quantized LiDAR XYZ and terminal flags. A miss emits no clearing ray."""
    origin, direction, hull, boxes, sizes = (
        np.asarray(data, dtype=np.float64) for data in (origin_container, beams, planes, poses, dimensions))
    if (origin.shape != (3,) or hull.shape != (7, 4)
            or not np.allclose(np.linalg.norm(hull[:, :3], axis=1), 1., atol=1e-7, rtol=0)
            or direction.ndim != 2 or direction.shape[1] != 3
            or sizes.ndim != 2 or sizes.shape[1] != 3 or boxes.shape != (len(sizes), 7)
            or not all(np.isfinite(a).all() for a in (origin, hull, boxes, sizes, direction))
            or np.any(sizes <= 0) or not max_range_m > 0):
        raise ValueError("invalid ray geometry")
    distances = hull[:, :3] @ origin + hull[:, 3]
    if np.any(distances <= 0):
        raise ValueError("LiDAR outside hull")
    lengths = np.linalg.norm(direction, axis=1)
    if np.any(lengths == 0) or not np.isfinite(lengths).all():
        raise ValueError("invalid beam direction")
    direction = direction / lengths[:, None]
    # First exit from the convex hull. A parallel plane imposes no range bound.
    rate = np.einsum("ij,kj->ik", direction, hull[:, :3])
    depth = np.divide(-distances, rate, out=np.full_like(rate, np.inf), where=rate < 0).min(axis=1)
    for pose, size in zip(boxes, sizes, strict=True):
        depth = np.minimum(depth, _box_entry(origin, direction, pose, size))
    hit = np.isfinite(depth) & (depth <= max_range_m)
    xyz = np.rint(direction[hit] * depth[hit, None] * UM_PER_M)
    if np.any(abs(xyz) > np.iinfo(np.int32).max):
        raise ValueError("return outside int32 micrometre range")
    # Label by the known hull at the measured endpoint, never by the hit box ID.
    residual = np.einsum("ij,kj->ik", origin + xyz / UM_PER_M, hull[:, :3]) + hull[:, 3]
    terminal = np.any(abs(residual) < 2 / UM_PER_M, axis=1)
    return xyz.astype(np.int32), terminal.astype(np.uint8)


def render_world(world: World, *, views=VIEWS, floor_xy_mm=FLOOR_XY_MM) -> tuple[Frame, ...]:
    """Emit the fixed pre-placement, post-settle and return scans."""
    floor_z_container = -world.planes[0, 3]
    targets = np.column_stack((floor_xy_mm / 1000., np.full(len(floor_xy_mm), floor_z_container)))
    frames = []
    for index, (stamp_ns, origin) in enumerate(views):
        poses = world.before if index == 0 else world.settled
        xyz, labels = first_returns(origin, targets - origin, world.planes,
                                    poses, world.dimensions[:len(poses)])
        frames.append(Frame(stamp_ns, origin, xyz, labels))
    return tuple(frames)
