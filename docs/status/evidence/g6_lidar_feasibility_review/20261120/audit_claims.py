#!/usr/bin/env python3
"""Audit the archived LiDAR counterfactual; never generate online evidence."""
import gzip
import hashlib
import json
from pathlib import Path
import sqlite3
import xml.etree.ElementTree as ET
from collections import Counter

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from uld_occ_observer.srv import ReadCells
from luggage_msgs.srv import CheckGraspLocalPaths

from luggage_mapping.observer import ObserverConfiguration, identity_record
from luggage_perception.motion_stability_filter import MotionStabilityGate


ROOT = Path(__file__).resolve().parents[5]
INPUT = ROOT / 'docs/status/evidence/g5_startup_observation_repair/20261120/claude_eval'
OUTPUT = Path(__file__).with_name('audit.json')


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    prep = INPUT / 'coverage1/runtime/prepare'
    launch = json.loads((INPUT / 'coverage1/runtime/launch.json').read_text())
    config = ObserverConfiguration.load(launch['map_owner']['geometry_file'],
                                        launch['map_owner']['config_file'])
    nx, ny, nz = config.dimensions_xyz
    traces = [json.loads(line) for line in (prep / 'boundaries.jsonl').read_text().splitlines()]
    groups, cursor = [], None
    consumed = [prep / 'boundaries.jsonl', INPUT / 'mid360_sim_free.npy']
    for row in traces:
        kind = row['boundary']
        if 'observer_read_cells' not in kind:
            continue
        path = prep / row['file']
        consumed.append(path)
        raw = gzip.decompress(path.read_bytes())
        if kind.endswith('request'):
            request = deserialize_message(raw, ReadCells.Request)
            cursor = request.cursor
            if cursor == 0:
                groups.append([])
        elif kind.endswith('response'):
            if cursor is None or not groups:
                raise ValueError('UNPAIRED_MAP_RESPONSE')
            groups[-1].append(deserialize_message(raw, ReadCells.Response))
            cursor = None
    pages = groups[-1]
    identity = identity_record(pages[0].identity)
    assert all(identity_record(p.identity) == identity and p.status == 'OK' for p in pages)
    states = np.frombuffer(b''.join(bytes(p.states) for p in pages), dtype=np.uint8)
    assert states.size == nx * ny * nz
    states = states.reshape(nz, ny, nx)
    simulated = np.load(INPUT / 'mid360_sim_free.npy', allow_pickle=False)
    assert simulated.shape == states.shape and simulated.dtype == np.bool_
    active = states != 3
    free = states == 1
    active_columns = np.any(active, axis=0)
    # Keep occupied cells blocked even when the idealized ray mask covers them.
    optimistic_free = free | (simulated & (states == 0))
    exact_free_columns = np.all(free | ~active, axis=0) & active_columns
    optimistic_free_columns = np.all(optimistic_free | ~active, axis=0) & active_columns
    any_ray_columns = np.any(simulated, axis=0)
    blocked_before = active & ~free
    blocked_after = active & ~optimistic_free
    def vertical_run_count(mask):
        starts = mask & ~np.concatenate((np.zeros_like(mask[:1]), mask[:-1]), axis=0)
        return int(starts.sum())

    bag = INPUT / 'coverage1/sensor_window/sensor_window_0.db3'
    connection = sqlite3.connect('file:' + str(bag) + '?mode=ro', uri=True)
    topics = dict(connection.execute('SELECT name,id FROM topics'))
    gate = MotionStabilityGate(joint_names=['elfin_joint%d' % i for i in range(1, 7)])
    eligibility = []
    for (raw,) in connection.execute(
            'SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/joint_states'],)):
        message = deserialize_message(bytes(raw), JointState)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        gate.update(message.name, message.position, message.velocity, stamp=stamp, now=stamp)
        if set(gate.joint_names).issubset(message.name):
            eligibility.append(gate.accepts_cloud(stamp, stamp))
    selection = np.linspace(0, len(eligibility)-1, 40).astype(int)

    model = INPUT / 'coverage1/runtime/robot.urdf'
    old_model = ROOT / 'docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/claude_eval/original3/runtime/robot.urdf'
    xml = ET.parse(model).getroot()
    optical_joint = next(j for j in xml.findall('joint') if j.get('name') == 'livox_optical_joint')
    sensor = next(s for s in xml.findall('.//sensor') if s.get('name') == 'mid360s')
    source = INPUT / 'mid360_sim.py'
    consumed += [Path(__file__), bag, model, old_model, source, INPUT / 'mid360_sim.json',
        INPUT / 'coverage1/driver/manifest.json', INPUT / 'coverage1/failure_window.json',
        INPUT / 'coverage1/reference_audit.json']
    consumed += [INPUT / 'coverage1/runtime/launch.json',
        Path(launch['map_owner']['geometry_file']), Path(launch['map_owner']['config_file']),
        ROOT / 'src/luggage_perception/luggage_perception/motion_stability_filter.py',
        ROOT / 'src/luggage_planning/luggage_planning/placement_prior/volume.py']
    native_requests, native_responses = [], []
    for row in traces:
        if row['boundary'] not in ('local_request', 'local_response'):
            continue
        path = prep / row['file']
        consumed.append(path)
        raw = gzip.decompress(path.read_bytes())
        if row['boundary'] == 'local_request':
            request = deserialize_message(raw, CheckGraspLocalPaths.Request)
            native_requests.append(dict(request_id=request.request_id, budget_s=request.budget_s,
                world_objects=len(request.scene.world.collision_objects),
                voxel_objects=sum('occ-voxel-' in o.id for o in request.scene.world.collision_objects)))
        else:
            response = deserialize_message(raw, CheckGraspLocalPaths.Response)
            diagnostics = json.loads(response.diagnostics_json)
            native_responses.append(dict(request_id=response.request_id, reason=response.reason,
                complete=response.complete, elapsed_s=response.elapsed_s,
                pick_branches=len(response.pick_branches), place_branches=len(response.place_branches),
                counters={k:diagnostics[k] for k in ('ik_attempts','collision_checks',
                    'collision_rejections','phase_counts') if k in diagnostics}))
    assert [r['request_id'] for r in native_requests] == [r['request_id'] for r in native_responses]
    result = dict(
        scope='offline audit of an idealized mask; not a fresh LiDAR integration or success estimate',
        map_identity=identity, dimensions_xyz=[nx, ny, nz],
        columns=dict(total=nx*ny, active=int(active_columns.sum()),
            archived_all_states_equal_free=int(np.all(free, axis=0).sum()),
            archived_all_active_cells_free=int(exact_free_columns.sum()),
            archived_unknown=int(np.any(states == 0, axis=0).sum()),
            archived_occupied=int(np.any(states == 2, axis=0).sum()),
            claimed_union_any_ray=int((np.all(free, axis=0) | any_ray_columns).sum()),
            optimistic_union_all_active_cells_free=int(optimistic_free_columns.sum()),
            optimistic_new_fully_free=int((optimistic_free_columns & ~exact_free_columns).sum())),
        cells=dict(active=int(active.sum()), free=int(free.sum()),
            unknown=int((states == 0).sum()), occupied=int((states == 2).sum()),
            optimistic_new_free=int((optimistic_free & ~free).sum())),
        vertical_blocked_runs=dict(before=vertical_run_count(blocked_before),
            optimistic_after=vertical_run_count(blocked_after),
            rule='active and state != free, consecutive Z only, matching placement_prior/volume.py'),
        sampled_pose_gate=dict(samples=40, eligible=int(sum(eligibility[i] for i in selection)),
            ineligible=int(sum(not eligibility[i] for i in selection)),
            rule='same current MotionStabilityGate at JointState stamps; not actual cloud arrival admission'),
        native_reason_counts=dict(Counter(r['reason'] for r in native_responses)),
        native_requests=native_requests, native_responses=native_responses,
        archived_lidar_topics=[name for name in topics if 'lidar' in name or 'livox' in name],
        model_identity_matches_old=sha(model) == sha(old_model),
        livox_optical_joint=optical_joint.find('origin').attrib,
        configured_sensor_scan=ET.tostring(sensor.find('lidar/scan'), encoding='unicode'),
        configured_sensor_range=ET.tostring(sensor.find('lidar/range'), encoding='unicode'),
        input_sha256={str(p.relative_to(ROOT)):sha(p) for p in consumed},
        missing_inputs=['actual raw/settled/masked LiDAR scan bytes and per-sensor integration receipts',
            'native scene object counts and service-stage profiling for matched LiDAR map'],
    )
    OUTPUT.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k:v for k,v in result.items() if k not in
        ('input_sha256', 'configured_sensor_scan', 'configured_sensor_range')}, indent=2))


if __name__ == '__main__':
    main()
