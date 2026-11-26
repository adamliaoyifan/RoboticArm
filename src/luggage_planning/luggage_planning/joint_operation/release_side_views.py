"""Measured-grid hints for the existing post-release view budget.

Predicted box faces select where to look, never write occupancy or certify a
placement. Top verification alone does not measure the lower side faces that
can become collision evidence during the next carry. Missing side coverage is
a best-effort view objective, not a new release/admission threshold.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def missing_side_samples(volume, container_from_box, dimensions):
    resolution = volume.resolution_m
    half = np.asarray(dimensions) / 2
    axes = [np.linspace(-size, size, max(1, int(np.ceil(2*size/resolution))),
                        endpoint=False) for size in half]
    axes = [values + size/len(values) for values, size in zip(axes, half)]
    points, normals = [], []
    for axis in (0, 1):
        lateral = 1-axis
        for sign in (-1, 1):
            for along in axes[lateral]:
                for z in axes[2]:
                    point = np.zeros(3)
                    point[axis], point[lateral], point[2] = sign*half[axis], along, z
                    normal = np.zeros(3); normal[axis] = sign
                    points.append(point); normals.append(normal)
    rotation = Rotation.from_quat(container_from_box.quaternion_xyzw)
    points = rotation.apply(points) + container_from_box.translation
    normals = rotation.apply(normals)
    keys = np.floor((points-volume.origin_container)/resolution).astype(int)
    size = np.asarray(volume.dimensions_xyz)
    inside = np.all((keys >= 0) & (keys < size), axis=1)
    measured = np.zeros(len(points), dtype=bool)
    valid = keys[inside]
    indices = valid[:, 0] + size[0]*(valid[:, 1]+size[1]*valid[:, 2])
    states = np.frombuffer(volume.states, dtype=np.uint8)
    measured[inside] = states[indices] == 2
    # Out-of-domain predictions cannot become actionable map evidence.
    missing = inside & ~measured
    return points[missing], normals[missing]


def visible_side_samples(points, normals, camera_position_container):
    """Facing test excludes the box's own back faces; other occlusion is unknown."""
    return points[np.sum((np.asarray(camera_position_container)-points)*normals, axis=1) > 0]
