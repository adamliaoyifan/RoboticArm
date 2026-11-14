"""Configured static BOX geometry shared by scene sync and admission.

All centres are world coordinates, sizes are metres. Pickup platform translation
is its bottom-frame origin; pedestal helpers already return a collision centre.
This module reads deployment configuration only, never simulated body state.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import (
    pedestal_collision_pose_in_world, pedestal_dimensions, pedestal_enabled,
    pickup_platform_config,
)


STATIC_BOX_IDS = ('robot_pedestal', 'pickup_platform')


def _triple(value, name, *, positive=False):
    array = np.asarray(value, dtype=float)
    if (array.shape != (3,) or not np.isfinite(array).all()
            or (positive and np.any(array <= 0))):
        raise ValueError('INVALID_STATIC_BOX_'+name)
    return array


@dataclass(frozen=True)
class StaticBox:
    object_id: str
    centre_world: tuple
    quaternion_world_xyzw: tuple
    dimensions: tuple


def static_workspace_boxes(config):
    """Return all enabled specs, validating every spec before any scene write."""
    result = []
    if pedestal_enabled(config):
        xyz, rpy = pedestal_collision_pose_in_world(config)
        centre = _triple(xyz, 'CENTRE')
        rotation = Rotation.from_euler('xyz', _triple(rpy, 'ROTATION'))
        dimensions = _triple(pedestal_dimensions(config), 'DIMENSIONS', positive=True)
        result.append(StaticBox('robot_pedestal', tuple(centre),
            tuple(rotation.as_quat()), tuple(dimensions)))
    if config.get('pickup_platform', {}).get('enabled', False):
        platform = pickup_platform_config(config)
        dimensions = _triple(platform['size'], 'DIMENSIONS', positive=True)
        bottom = _triple(platform['translation'], 'BOTTOM')
        rotation = Rotation.from_euler('xyz', _triple(platform['rotation_rpy'], 'ROTATION'))
        centre = bottom + rotation.apply((0., 0., dimensions[2]/2))
        result.append(StaticBox('pickup_platform', tuple(centre),
            tuple(rotation.as_quat()), tuple(dimensions)))
    return tuple(result)


def required_static_object_ids(config):
    from luggage_description.scene_mesh_utils import container_model_name
    return frozenset((container_model_name(config), *(b.object_id for b in static_workspace_boxes(config))))
