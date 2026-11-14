"""Descriptive recorded-case strata; never placement or reachability policy."""
import itertools
import math

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.container_geometry import descriptor_from_scene_config, opening_inward_datum
from luggage_description.scene_tf_config_utils import (
    container_opening_aperture_corners_in_container, world_transform,
)
from luggage_planning.placement_prior.contracts import Transform


STRATA = tuple(itertools.product(('floor', 'stack'), ('shallow', 'deep'), (0, 90, 180, 270)))


def classify_case(task_mode, world_from_box, scene):
    if task_mode not in ('floor', 'stack'):
        return dict(status='unclassified', reason='explicit_floor_or_stack_task_required')
    geometry = descriptor_from_scene_config(scene)
    corners = container_opening_aperture_corners_in_container(scene)
    opening, inward = opening_inward_datum(geometry, corners)
    xyz, rpy = world_transform(scene, 'container_link')
    world_from_container = Transform(tuple(xyz), tuple(Rotation.from_euler('xyz', rpy).as_quat()))
    box = world_from_container.inverse().compose(world_from_box)
    depth = float(np.dot(np.asarray(box.translation)-opening, inward))
    midpoint = float(np.dot(np.asarray((0., 0., (geometry.floor_z+geometry.ceiling_z)/2))-opening, inward))
    rotation = Rotation.from_quat(box.quaternion_xyzw).as_matrix()
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    headings = [heading for heading in (0, 90, 180, 270)
                if np.allclose(rotation, Rotation.from_euler('z', heading, degrees=True).as_matrix(),
                               atol=1e-9, rtol=0.)]
    # 1e-9 is a numerical equality check on constructed rotation matrices, not
    # a measured orientation tolerance or authority to snap a box pose.
    result = dict(task_mode=task_mode, depth_m=depth, depth_midpoint_m=midpoint,
                  box_center_container_m=box.translation, yaw_rad=yaw,
                  opening_container_m=opening, inward_container=inward)
    if len(headings) != 1:
        return dict(result, status='unclassified', reason='recorded_pose_not_directed_quarterturn')
    return dict(result, status='classified', heading_deg=headings[0],
                depth_band='shallow' if depth < midpoint else 'deep')


def inventory_strata(cases):
    rows = []
    for task, depth, heading in STRATA:
        matches = [c['case_id'] for c in cases if c['stratum'].get('status') == 'classified'
            and (c['stratum']['task_mode'], c['stratum']['depth_band'], c['stratum']['heading_deg']) == (task, depth, heading)]
        rows.append(dict(task_mode=task, depth_band=depth, heading_deg=heading,
            status='available' if matches else 'missing', case_ids=matches,
            representative=matches[0] if matches else None,
            reason='recorded_case_available' if matches else 'no_recorded_case_in_input_runs'))
    return rows
