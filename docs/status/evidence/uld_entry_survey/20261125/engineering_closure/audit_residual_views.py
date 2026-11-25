"""Offline finite-pool diagnostic. Predictions never clear observed unknown.

Uses this run's own scene and final leased snapshot, not another run's scene.
Cell exclusion uses one separating cone face for the entire voxel; retaining a
voxel only means not excluded by this necessary portal condition. This is not
physical visibility or a global impossibility proof.
"""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReadCells
from moveit_msgs.srv import GetPlanningScene
from sensor_msgs.msg import CameraInfo, JointState
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot, identity_record
from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_gazebo.startup_observation import aperture_camera_pose
from luggage_planning.geometry.observation_intents import entry_intent_pool, refine
from luggage_planning.geometry.observation_view_inputs import ObservationViewInputs


def cone_excluded(eye, vertices, aperture):
    """Sufficient whole-box exclusion from a convex portal cone, closed edges."""
    rays = aperture-eye
    normals = np.cross(rays, np.roll(rays, -1, axis=0))
    center = aperture.mean(axis=0)-eye
    normals *= np.where(normals@center < 0, -1., 1.)[:, None]
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    # Strict separation keeps tangencies/roundoff on the possible side.
    return np.any(np.max((vertices-eye)@normals.T, axis=1) < -1e-10, axis=1)


def controls():
    portal = np.array([[0., -1., -1.], [0., 1., -1.], [0., 1., 1.], [0., -1., 1.]])
    eye = np.array([-1., 0., 0.])
    offsets = np.array(list(itertools.product([-.1, .1], repeat=3)))
    boxes = np.array([[1., 0., 0.], [1., 4., 0.], [1., 2., 0.]])[:, None, :]+offsets
    expected = [False, True, False]
    assert cone_excluded(eye, boxes, portal).tolist() == expected
    rot = Rotation.from_euler('xyz', [.4, -.8, 1.2]).as_matrix()
    shift = np.array([2., -4., 3.])
    assert cone_excluded(eye@rot.T+shift, boxes@rot.T+shift, portal@rot.T+shift).tolist() == expected
    return {'center': 'possible', 'outside': 'excluded', 'straddling': 'possible', 'rigid_transform': 'matched'}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('run', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--revision', type=int, required=True)
    a = p.parse_args()
    assert not a.output.exists()
    control_result = controls()  # Before reading any observed values.
    launch = json.loads((a.run/'runtime/launch.json').read_bytes())
    cfg = ObserverConfiguration.load(launch['map_owner']['geometry_file'], launch['map_owner']['config_file'])
    manifest = json.loads((a.run/'driver/manifest.json').read_bytes())
    cols, states, sources = [], bytearray(), bytearray()
    consumed = []
    for row in manifest['records']:
        name = row['file']
        raw = (a.run/'driver'/name).read_bytes()
        if 'observer_' not in name:
            continue
        consumed.append({'file': name, 'sha256': hashlib.sha256(raw).hexdigest()})
        if 'observer_get_snapshot_response' in name:
            msg = deserialize_message(raw, GetSnapshot.Response)
            if msg.status == 'OK':
                identity, generation = identity_record(msg.identity), msg.validity.generation
                cols, states, sources = [], bytearray(), bytearray()
        elif 'observer_read_surface_response' in name:
            msg = deserialize_message(raw, ReadSurface.Response)
            for i in range(len(msg.x)):
                cols.append({field: getattr(msg, field)[i] for field in
                    ['x', 'y', 'active_count', 'known_count', 'has_occupied', 'top_z']})
        elif 'observer_read_cells_response' in name:
            msg = deserialize_message(raw, ReadCells.Response)
            states.extend(msg.states)
            sources.extend(msg.evidence_sources)
            if msg.done:
                snapshot = assemble_snapshot(cfg, identity, generation, cols, states,
                    scene_revision=launch['scene_revision'], request_id='offline-residual-audit', evidence_sources=sources)
                if snapshot.source.map_revision == a.revision:
                    break
    assert snapshot.source.map_revision == a.revision
    model = StartupViewJointModel.load(a.run/'runtime', launch['model_sha256'])
    scene_path = sorted((a.run/'driver').glob('*before_observe_uld_aperture_aim_response.cdr'))[-1]
    info_path = sorted((a.run/'driver').glob('*startup_view_camera_info.cdr'))[-1]
    selected_path = sorted((a.run/'driver').glob('*startup_view_joint_selection.json.cdr'))[-1]
    for path in (scene_path, info_path, selected_path):
        consumed.append({'file': path.name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    scene = deserialize_message(scene_path.read_bytes(), GetPlanningScene.Response).scene
    info = deserialize_message(info_path.read_bytes(), CameraInfo)
    selected = json.loads(selected_path.read_bytes())
    names = selected['joint_names']
    seed = JointState(name=names, position=selected['selected'])
    inputs = ObservationViewInputs(launch, SimpleNamespace(epoch=int(snapshot.source.epoch), snapshot=snapshot),
        scene, model, info, lambda: None, enabled_sensors=launch['observer_inputs']['integrated_sensors'],
        sample_remaining_unknown=True)
    flat = np.flatnonzero((np.frombuffer(snapshot.volume.states, dtype=np.uint8) == 0) & np.array(snapshot.volume.active))
    nx, ny, _ = snapshot.volume.dimensions_xyz
    keys = np.column_stack((flat % nx, flat//nx % ny, flat//(nx*ny)))
    vertices = np.array(snapshot.volume.origin_container)+(keys[:, None, :]+
        np.array(list(itertools.product([0., 1.], repeat=3))))*snapshot.volume.resolution_m
    config = load_scene_tf_config(launch['resolved']['scene_tf_config'])
    xyz, rpy = world_transform(config, 'container_link')
    rotation = Rotation.from_euler('xyz', rpy)
    vertices = rotation.apply(vertices.reshape(-1, 3)).reshape(-1, 8, 3)+xyz
    center = inputs.corners.mean(axis=0)
    uv = (inputs.corners-center)@inputs.axes[1:].T
    aperture = inputs.corners[np.argsort(np.arctan2(uv[:, 1], uv[:, 0]))]
    maybe_any, predicted_any = np.zeros(len(flat), dtype=bool), np.zeros(len(inputs.keys), dtype=bool)
    rows = []
    for name, pose in entry_intent_pool(aperture_camera_pose(launch, info), inputs.corners, inputs.axes):
        hint, diagnostics = refine(model, names, seed, pose)
        if hint is None:
            rows.append({'name': name, 'refined': False, 'diagnostics': diagnostics})
            continue
        row = {'name': name, 'refined': True, 'sensors': []}
        for sensor, path in inputs.sensor_paths.items():
            eye = model.robot.tcp(hint, path)[:3, 3]
            excluded = cone_excluded(eye, vertices, aperture)
            maybe_any |= ~excluded
            row['sensors'].append({'sensor': sensor, 'origin_container': rotation.inv().apply(eye-xyz).tolist(),
                'whole_unknown_voxels_portal_excluded': int(excluded.sum())})
        predicted = inputs.visibility(hint)
        predicted_any |= predicted
        row['sample_predicted_gain'] = int(predicted.sum())
        rows.append(row)
    result = dict(scope='27 finite endpoint proposals; whole-voxel exclusion and sampled visibility; no motion admission, no global infeasibility claim',
        controls=control_result, run=str(a.run), consumed=consumed, source=inputs.record['source'],
        unknown_count=len(flat), prediction_sample_count=len(inputs.keys),
        union_sample_predicted_visible=int(predicted_any.sum()),
        whole_unknown_voxels_excluded_by_every_refined_endpoint=int((~maybe_any).sum()),
        excluded_native_keys=flat[~maybe_any].tolist(),
        unrefined_proposals_are_not_unreachable=True, seed_source=selected_path.name,
        rows=rows, limitations=['Seed is last selected endpoint, not hypothetical future callback.',
            'An unrefined proposal may have another native IK branch.',
            'Finite endpoints exclude neither rays during transit nor other endpoints.',
            'Predictions omit real scene mesh/material/sampling and do not update evidence.'])
    a.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k in ['controls','unknown_count','prediction_sample_count',
        'union_sample_predicted_visible','whole_unknown_voxels_excluded_by_every_refined_endpoint']}))


if __name__ == '__main__':
    main()
