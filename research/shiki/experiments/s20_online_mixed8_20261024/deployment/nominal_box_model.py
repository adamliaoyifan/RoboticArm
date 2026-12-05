"""Separate observed suction anchor from operator-declared planning geometry.

No SDK or motion. Nominal dimensions are not new sensor measurements.
"""
from copy import deepcopy
from pathlib import Path
import sys
import importlib.util
import xml.etree.ElementTree as ET
import numpy as np


def uses_nominal_model(profile):
    return profile.get('task_mode') == 'stacked14' and bool(
        profile['packing'].get('nominal_arrivals_m'))


def add_attachment_collisions(xml, profile):
    """Planning-only copy of the known lidar housing, which is visual-only in ROS.

The site URDF omits it to avoid GPU-lidar self hits. Collision planning has no
such sensor requirement and must include the housing when using 3D CAD gates.
"""
    if not uses_nominal_model(profile):
        return []
    link=xml.find("link[@name='mid360_mount_frame']")
    if link is None:
        raise ValueError('Required Mid360 housing missing from planning robot model')
    if link.find('collision') is not None:
        return []
    visual=link.find('visual')
    if visual is None or visual.find('geometry/box') is None:
        raise ValueError('Known Mid360 housing box missing from planning robot model')
    collision=ET.SubElement(link,'collision',name='planning_mid360_housing')
    for tag in ('origin','geometry'):
        value=visual.find(tag)
        if value is not None:collision.append(deepcopy(value))
    return ['mid360_mount_frame']


def planning_robot(site_urdf, destination, profile):
    here=Path(__file__).resolve().parent
    experiment=here.parent
    root=experiment.parents[1]
    spec=importlib.util.spec_from_file_location('nominal_site_fk',experiment/'pose_readback/measured_pose.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    xml=module.site_empty_urdf(Path(site_urdf),root/'reproductions/ludan_greedy_20261023')
    additions=add_attachment_collisions(xml,profile)
    ET.ElementTree(xml).write(destination,encoding='unicode')
    return additions


def planning_box(fitted, profile, source_index):
    result = deepcopy(fitted)
    if not uses_nominal_model(profile):
        return result
    packing = profile['packing']
    models = packing['nominal_arrivals_m']
    if not isinstance(source_index, int) or not 0 <= source_index < len(models):
        raise ValueError('No declared nominal dimensions for this arrival index')
    if packing.get('nominal_pose_anchor') != 'observed_top_center_symmetric':
        raise ValueError('Nominal model requires the explicit observed-top symmetric anchor')
    dims = np.asarray(models[source_index], dtype=float)
    top = np.asarray(fitted['top_center_world_m'], dtype=float)
    observed = np.asarray(fitted['T_world_box'], dtype=float)
    if dims.shape != (3,) or not np.isfinite(dims).all() or np.any(dims <= 0):
        raise ValueError('Nominal dimensions must contain three finite positive metres')
    if top.shape != (3,) or observed.shape != (4, 4) or not (
            np.isfinite(top).all() and np.isfinite(observed).all()):
        raise ValueError('A finite observed top centre and orientation are required')
    rotation = observed[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or not np.isclose(
            np.linalg.det(rotation), 1., atol=1e-5):
        raise ValueError('Observed box orientation is not a rigid rotation')
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = top - rotation[:, 2] * dims[2] / 2
    corners = np.array([[x, y, z] for x in (-.5, .5) for y in (-.5, .5)
                        for z in (-.5, .5)]) * dims
    corners = corners @ rotation.T + transform[:3, 3]
    top_corners = np.array([[x, y, 0.] for x, y in
                           ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))]) * dims
    top_corners = top_corners @ rotation.T + top
    model = dict(source='operator-declared design dimensions including wheels',
        source_index=source_index, arrival_number=13 + source_index,
        dimensions_m=dims.tolist(), pose_anchor='observed_top_center_symmetric',
        wheel_asymmetry_modelled=False,
        assumption='Operator-selected symmetric envelope about the observed suction centre; wheel-side offset is not inferred',
        T_world_box=transform.tolist())
    result.update(observed_dimensions_m=deepcopy(fitted['dimensions_m']),
        observed_T_world_box=deepcopy(fitted['T_world_box']),
        dimensions_m=dims.tolist(), planning_dimensions_m=dims.tolist(),
        T_world_box=transform.tolist(), top_center_world_m=top.tolist(),
        top_corners_world_m=top_corners.tolist(),
        aabb_min_world_m=corners.min(axis=0).tolist(),
        aabb_max_world_m=corners.max(axis=0).tolist(),
        largest_face_up=bool(dims[2] <= min(dims[:2])),
        nominal_planning_model=model)
    return result


def validate_centered_grasp(candidate, observed_top):
    if not np.allclose(candidate.get('tcp_offset_box_xy_m', [np.nan, np.nan]),
                       [0., 0.], atol=1e-9):
        return False
    transform = np.asarray(candidate.get('T_world_tcp_geometric', candidate.get('T_world_tcp')), dtype=float)
    return bool(transform.shape == (4, 4) and np.isfinite(transform).all() and
                np.allclose(transform[:3, 3], observed_top, rtol=0, atol=1e-8))


def centered_grasp(tool_urdf, fitted, profile, source_index, contact_offset_z_m):
    """Use observed centre/normal and design dimensions; record both separately."""
    if not np.isfinite(contact_offset_z_m):
        raise ValueError('Contact offset must be finite')
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'perception'))
    from grasp_interface import EnvelopeGraspPlanner
    model = planning_box(fitted, profile, source_index)
    result = EnvelopeGraspPlanner(tool_urdf).plan(model,
        preferred_fixture_direction_world=[1, 0, 0])
    if result['selected'] is None:
        raise ValueError('No centred grasp from the declared planning geometry')
    angle = result['selected']['angle_deg']
    candidates = []
    for original in result['candidates']:
        candidate = deepcopy(original)
        geometric = np.asarray(candidate['T_world_tcp'], dtype=float)
        contact = geometric.copy()
        contact[2, 3] += contact_offset_z_m
        candidate.update(T_world_tcp_geometric=geometric.tolist(), T_world_tcp=contact.tolist(),
            tcp_position_world_m=contact[:3, 3].tolist(),
            contact_offset_world_m=[0., 0., contact_offset_z_m],
            T_tcp_box_estimated=(np.linalg.inv(contact) @ np.asarray(model['T_world_box'])).tolist())
        candidates.append(candidate)
    result.update(candidates=candidates,
        selected=next(c for c in candidates if c['angle_deg'] == angle),
        observed_dimensions_m=deepcopy(fitted['dimensions_m']),
        planning_dimensions_m=deepcopy(model['dimensions_m']),
        suction_anchor='current observed top centre and orientation',
        nominal_planning_model=model.get('nominal_planning_model'),
        fit_check_basis='declared nominal design top' if model.get('nominal_planning_model') else 'observed top',
        contact_offset_basis='World vertical position offset; not force control')
    return result
