"""Rigid motion over one measured interval, used only by the per-ray sensor."""
import math

import numpy as np
from numba import njit
from scipy.spatial.transform import Rotation


def segments(transforms):
    """Pack (parts, 2, 4, 4) poses for the interval kernels.

    Each float64 row is R0 (0:9), local axis (9:12), radians (12),
    world position (13:16), and world displacement (16:19).
    """
    count = len(transforms)
    rotations = Rotation.from_matrix(transforms[:, :, :3, :3].reshape(-1, 3, 3))
    start = rotations[::2]
    relative = (start.inv() * rotations[1::2]).as_rotvec()
    angle = np.linalg.norm(relative, axis=1)
    axis = relative / np.where(angle == 0., 1., angle)[:, None]
    xyz = transforms[:, :, :3, 3]
    return np.column_stack((start.as_matrix().reshape(count, 9), axis, angle,
                            xyz[:, 0], xyz[:, 1] - xyz[:, 0]))


@njit(inline="always")
def rotate(p, x, y, z, sine, cosine):
    """Rodrigues rotation in the start frame. p[9:12] is the local unit axis."""
    a, b, c = p[9], p[10], p[11]
    projection = (1. - cosine) * (a*x + b*y + c*z)
    return (cosine*x + sine*(b*z - c*y) + a*projection,
            cosine*y + sine*(c*x - a*z) + b*projection,
            cosine*z + sine*(a*y - b*x) + c*projection)


@njit(inline="always")
def forward(p, x, y, z, fraction):
    angle = fraction*p[12]
    u, v, w = rotate(p, x, y, z, math.sin(angle), math.cos(angle))
    return (p[0]*u + p[1]*v + p[2]*w,
            p[3]*u + p[4]*v + p[5]*w,
            p[6]*u + p[7]*v + p[8]*w)


@njit(inline="always")
def inverse(p, x, y, z, sine, cosine):
    # Transpose the start rotation first, then undo the relative rotation.
    return rotate(p, p[0]*x + p[3]*y + p[6]*z,
                  p[1]*x + p[4]*y + p[7]*z,
                  p[2]*x + p[5]*y + p[8]*z, -sine, cosine)


@njit
def world_rays(sensor, unit, fractions):
    rays = np.empty((len(unit), 6))
    for i in range(len(unit)):
        f = fractions[i]
        for j in range(3):
            rays[i, j] = sensor[13+j] + f*sensor[16+j]
        rays[i, 3], rays[i, 4], rays[i, 5] = forward(sensor, unit[i, 0], unit[i, 1], unit[i, 2], f)
    return rays


@njit
def local_rays(p, sensor, bounds, rays, fractions, packed, indices):
    # Bound every point of the moving box relative to the moving sensor.
    # Rotation of the box centre travels at most angle * |centre|. Relative
    # translation is linear. Thus all hits are in this single padded cone.
    centre = (bounds[0]+bounds[1]) * .5
    radius = np.linalg.norm(bounds[1]-bounds[0]) * .5
    offset = p[:9].reshape(3, 3) @ centre + (p[13:16]-sensor[13:16])
    radius += p[12]*np.linalg.norm(centre) + np.linalg.norm(p[16:19]-sensor[16:19])
    distance = np.linalg.norm(offset)
    radius += 32*np.finfo(np.float32).eps*(1. + distance + radius + np.linalg.norm(centre))
    projection_limit = math.sqrt(distance*distance-radius*radius) if distance > radius else -math.inf
    count = 0
    for i in range(len(rays)):
        dx, dy, dz = rays[i, 3], rays[i, 4], rays[i, 5]
        if dx*offset[0] + dy*offset[1] + dz*offset[2] < projection_limit:
            continue
        f = fractions[i]
        sine, cosine = math.sin(f*p[12]), math.cos(f*p[12])
        x = rays[i, 0] - (p[13]+f*p[16])
        y = rays[i, 1] - (p[14]+f*p[17])
        z = rays[i, 2] - (p[15]+f*p[18])
        packed[count, 0], packed[count, 1], packed[count, 2] = inverse(p, x, y, z, sine, cosine)
        packed[count, 3], packed[count, 4], packed[count, 5] = inverse(p, dx, dy, dz, sine, cosine)
        indices[count] = i
        count += 1
    return count


def cast_interval(scene, states, unit, fractions):
    precise = getattr(scene, "precision", False)
    if precise:
        from .live_bvh import cast
    else:
        import open3d as o3d

    active = len(scene._carryon_parts)
    if active > 1:
        left, right = (s["arrival"]["generation"] for s in states)
        if (any(type(g) is not int or g % 2 != 1 or not 0 < g < 2*active for g in (left, right))
                or right-left not in (0, 2) or any(len(s["bodies"]) != active for s in states)):
            raise ValueError("invalid staged motion")
        active = (left+1)//2
    # Every fraction is strictly below one. The right endpoint cannot
    # introduce a staged body into an earlier measurement.
    future = scene._carryon_parts[active:]
    parts = [part for i, part in enumerate(scene._parts)
             if part.name != "mid360_mount_frame" and i not in future]
    endpoints = np.empty((len(parts)+1, 2, 4, 4))
    endpoints[0] = [scene._part_pose(s, "livox_frame") for s in states]
    identity = np.eye(4)
    for j, part in enumerate(parts, 1):
        endpoints[j] = identity if part.pose is None else [part.pose(s) for s in states]
    motions = segments(endpoints)
    rays = world_rays(motions[0], unit, fractions)
    packed = np.empty((len(unit), 6), dtype=np.float64 if precise else np.float32)
    indices = np.empty(len(unit), dtype=np.int64)
    best = np.full(len(unit), np.inf)
    for part, p in zip(parts, motions[1:]):
        if precise and part.pose is None:
            # Static triangles are already in world coordinates. The tree
            # handles all rejection, without a second transform or gather.
            np.minimum(best, cast(part.tree, rays), out=best)
            continue
        count = local_rays(p, motions[0], part.bounds, rays, fractions, packed, indices)
        if count:
            if precise:
                hit = cast(part.tree, packed[:count])
            else:
                hit = part.scene.cast_rays(o3d.core.Tensor.from_numpy(packed[:count]))["t_hit"].numpy()
            selected = indices[:count]
            best[selected] = np.minimum(best[selected], hit)
    return best


def prepare(scene):
    """Compile before the worker signals readiness, outside the sensor clock."""
    from numba import float32, float64, int64, typeof

    vector = float64[::1]
    matrix = float64[:, ::1]
    output = float32[:, ::1]
    if getattr(scene, "precision", False):
        from .live_bvh import cast
        output = matrix
        unit_directions.compile((matrix,))
        project.compile((matrix, vector, float64, float64, float64))
        cast(scene._parts[0].tree, np.array([[0., 0., 0., 1., 0., 0.]]))
    world_rays.compile((vector, matrix, vector))
    # Trimesh bounds may be read-only, a distinct Numba signature.
    for bounds in {typeof(part.bounds) for part in scene._parts}:
        local_rays.compile((vector, vector, bounds, matrix, vector, output, int64[::1]))


@njit
def unit_directions(rays):
    unit = np.empty_like(rays)
    for i in range(len(rays)):
        x, y, z = rays[i]
        length = math.sqrt(x*x+y*y+z*z)
        if not math.isfinite(length) or length == 0.:
            raise ValueError("invalid motion rays")
        unit[i,0], unit[i,1], unit[i,2] = x/length, y/length, z/length
    return unit


@njit
def project(unit, best, near, far, resolution):
    xyz = np.full(unit.shape, np.inf, dtype=np.float32)
    for i, raw in enumerate(best):
        if near <= raw <= far:
            distance = np.rint(raw/resolution)*resolution
            for j in range(3):
                xyz[i,j] = unit[i,j]*distance
    return xyz
