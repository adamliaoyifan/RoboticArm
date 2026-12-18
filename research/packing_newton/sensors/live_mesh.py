"""Geometry loading for the live mesh renderer. Metres, world frame unless said."""
from hashlib import sha256
import io

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation


def checked_bytes(path, expected):
    data = path.read_bytes()
    if sha256(data).hexdigest() != expected:
        raise ValueError(f"changed input {path}")
    return data


def load(path, expected):
    """SHA256-gated mesh read, one welded triangulation per solid."""
    data = checked_bytes(path, expected)
    mesh = trimesh.load_mesh(io.BytesIO(data), file_type="stl")
    if not len(mesh.faces):
        raise ValueError(f"empty mesh {path}")
    return mesh


def merge(meshes):
    """Concatenate meshes, keeping each input's vertices and winding."""
    vertices = np.concatenate([np.asarray(m.vertices) for m in meshes])
    faces = []
    offset = 0
    for mesh in meshes:
        faces.append(np.asarray(mesh.faces) + offset)
        offset += len(mesh.vertices)
    return trimesh.Trimesh(vertices=vertices, faces=np.concatenate(faces), process=False)


def quat_matrix(xyzw):
    """Local-to-parent matrix for a unit quaternion."""
    xyzw = np.asarray(xyzw, dtype=float)
    norm = np.linalg.norm(xyzw)
    if not np.isfinite(norm) or abs(norm - 1.0) > 1e-5:
        raise ValueError("invalid pose quaternion")
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    return pose


def rpy_matrix(xyz, rpy):
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    pose[:3, 3] = xyz
    return pose


def box(size, xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    """Box mesh in a posed frame; the pose is part of the returned mesh."""
    pose = rpy_matrix(xyz, rpy)
    mesh = trimesh.creation.box(extents=np.asarray(size, dtype=float))
    mesh.apply_transform(pose)
    return mesh


def world_bounds(bounds, pose):
    """AABB of transformed local bounds corners."""
    corners = np.array(
        [[x, y, z] for x in bounds[:, 0] for y in bounds[:, 1] for z in bounds[:, 2]]
    )
    points = corners @ pose[:3, :3].T + pose[:3, 3]
    return points.min(axis=0), points.max(axis=0)
