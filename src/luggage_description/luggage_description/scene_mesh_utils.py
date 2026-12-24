#!/usr/bin/env python3
"""Resolve scene meshes from the description package or a source checkout."""

import os
from pathlib import Path

from luggage_description.scene_tf_config_utils import gazebo_container_model


def container_model_name(scene_config):
    return gazebo_container_model(scene_config)


def _container_mesh(scene_config, filename):
    relative = Path("meshes") / container_model_name(scene_config) / filename
    try:
        from ament_index_python.packages import get_package_share_directory
        root = Path(get_package_share_directory("luggage_description"))
    except (ImportError, LookupError):
        source = Path(__file__).resolve().parents[1] / relative
        return source, source.as_uri()
    return root / relative, f"package://luggage_description/{relative}"


def container_visual_mesh_resource(scene_config):
    path, uri = _container_mesh(scene_config, "container_visual.stl")
    return uri if path.is_file() else ""


def container_collision_mesh_path(scene_config):
    path, _ = _container_mesh(scene_config, "container_collision.stl")
    return str(path)


def container_visual_mesh_path(scene_config):
    path, _ = _container_mesh(scene_config, "container_visual.stl")
    return str(path)


def require_existing_mesh(path):
    """Validate a mesh path and return it, raising a useful error if missing."""
    if not os.path.exists(path):
        raise FileNotFoundError("Container mesh not found: %s" % path)
    return path
