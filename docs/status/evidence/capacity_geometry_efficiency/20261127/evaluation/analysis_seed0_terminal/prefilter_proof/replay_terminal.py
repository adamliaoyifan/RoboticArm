"""Replay only preserved terminal-window requests; no nodes, RPCs or scoring."""
from collections import Counter
from datetime import datetime, timezone
import gzip
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time

from luggage_msgs.srv import CheckGraspLocalPaths
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
import numpy as np
from luggage_planning.joint_operation import target_geometry_prefilter as prefilter


OUT = Path(__file__).resolve().parent
CAPTURE = OUT.parent
PRODUCT = Path('/tmp/elfin-capacity-geometry-20261127')
EXPECTED_REVISION = '6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def encoded(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':')).encode()


def pose(value):
    return {'translation': [value.position.x, value.position.y, value.position.z],
            'quaternion_xyzw': [value.orientation.x, value.orientation.y,
                                value.orientation.z, value.orientation.w]}


def category(identity):
    if identity.startswith('joint-operation-placed:'):
        return 'own_placed_box'
    if identity.startswith('placement-prior-occ-voxel-'):
        return 'observed_occ_voxel'
    return 'other_world_object'


def integer(value):
    return int.from_bytes(value, 'little') if isinstance(value, bytes) else int(value)


def main():
    start = time.time()
    revision = subprocess.check_output(['git', '-C', str(PRODUCT), 'rev-parse', 'HEAD'], text=True).strip()
    assert revision == EXPECTED_REVISION, revision
    source = Path(prefilter.__file__).resolve()
    assert source == PRODUCT / 'src/luggage_planning/luggage_planning/joint_operation/target_geometry_prefilter.py'
    source_rel = str(source.relative_to(PRODUCT))
    assert source.read_bytes() == subprocess.check_output(['git', '-C', str(PRODUCT), 'show', revision + ':' + source_rel])
    capture = json.loads((CAPTURE / 'capture.json').read_text())
    runtime = Path(capture['run']) / 'runtime/prepare'
    journal = [json.loads(line) for line in (CAPTURE / 'prepare_boundaries_terminal.jsonl').read_text().splitlines()]
    trace = json.loads((CAPTURE / 'trace.json').read_text())
    trace_rejects = {row[1]: row[2] for row in trace if row[0] == 'candidate_prefilter_rejected'}
    used_inputs = {}

    def payload(record):
        path = runtime / record['file']
        stored = path.read_bytes()
        assert sha(stored) == record['stored_sha256'], str(path)
        raw = gzip.decompress(stored) if record['encoding'] == 'gzip' else stored
        assert sha(raw) == record['sha256'] and len(raw) == record['bytes'], str(path)
        used_inputs[str(path)] = dict(record)
        return raw

    candidate_records, endpoint_records, responses = {}, {}, {}
    for record in journal:
        kind = record['boundary']
        if kind in ('local_candidate_prefilter', 'local_prefilter'):
            value = json.loads(payload(record))
            index = candidate_records if kind == 'local_candidate_prefilter' else endpoint_records
            assert value['request_id'] not in index
            index[value['request_id']] = (value, record)
        elif kind == 'local_response':
            value = deserialize_message(payload(record), CheckGraspLocalPaths.Response)
            assert value.request_id not in responses
            responses[value.request_id] = (value, record)

    rows, witness_objects = [], {}
    with (OUT / 'requests.jsonl').open('w') as handle:
        for record in journal:
            if record['boundary'] not in ('local_prefilter_request', 'local_request'):
                continue
            raw = payload(record)
            request = deserialize_message(raw, CheckGraspLocalPaths.Request)
            before = time.perf_counter()
            verdict = prefilter.prefilter_place_targets(request)
            elapsed = time.perf_counter() - before
            actual = json.loads(json.dumps(verdict.record()))
            diagnostic, diagnostic_record = candidate_records[request.request_id]
            expected = {key: diagnostic[key] for key in actual}
            rejected_input = record['boundary'] == 'local_prefilter_request'
            targets = {key: pose(getattr(request, key)) for key in
                       ('place_box_world', 'place_entry_world', 'box_from_tcp')}
            targets['box_wdh'] = list(request.box_wdh)
            payload_geometry = {key: targets[key] for key in ('box_from_tcp', 'box_wdh')}
            scene_raw = serialize_message(request.scene)
            world_raw = serialize_message(request.scene.world)
            acm_raw = serialize_message(request.scene.allowed_collision_matrix)
            scene_fields = message_to_ordereddict(request.scene)
            world_object_fields = {obj['id']: obj for obj in scene_fields['world']['collision_objects']}
            objects = {obj.id: obj for obj in request.scene.world.collision_objects}
            collision_details = []
            for collision in actual['collisions']:
                obj = objects[collision['object_id']]
                object_sha = sha(encoded(world_object_fields[obj.id]))
                detail = dict(collision, object_category=category(obj.id), object_fields_sha256=object_sha,
                              object_cdr_sha256=sha(serialize_message(obj)),
                              acm_allows=prefilter._acm_allows(request.scene.allowed_collision_matrix, obj.id))
                collision_details.append(detail)
                if object_sha not in witness_objects:
                    witness_objects[object_sha] = {
                        'object_id': obj.id, 'category': category(obj.id),
                        'frame_id': obj.header.frame_id, 'operation': integer(obj.operation),
                        'outer_pose': pose(obj.pose),
                        'primitives': [{'type': integer(shape.type), 'dimensions': list(shape.dimensions),
                                        'pose': pose(local_pose)}
                                       for shape, local_pose in zip(obj.primitives, obj.primitive_poses)]}
            row = {
                'request_file': str(runtime / record['file']), 'request_sha256': sha(raw),
                'boundary': record['boundary'], 'request_id': request.request_id,
                'snapshot_id': request.snapshot_id, 'model_sha256': request.model_sha256,
                'diagnostic_file': str(runtime / diagnostic_record['file']),
                'diagnostic_sha256': diagnostic_record['sha256'],
                'candidate_diagnostic_snapshot_matches': request.snapshot_id == diagnostic['snapshot_id'],
                'candidate_diagnostic_exact_match': actual == expected,
                'rejected': verdict.rejected, 'prefilter_elapsed_s': elapsed,
                'scene_cdr_sha256': sha(scene_raw), 'scene_cdr_bytes': len(scene_raw),
                'world_cdr_sha256': sha(world_raw), 'acm_cdr_sha256': sha(acm_raw),
                'scene_fields_sha256': sha(encoded(scene_fields)),
                'world_fields_sha256': sha(encoded(scene_fields['world'])),
                'acm_fields_sha256': sha(encoded(scene_fields['allowed_collision_matrix'])),
                'robot_state_fields_sha256': sha(encoded(scene_fields['robot_state'])),
                'scene_is_diff': request.scene.is_diff, 'robot_state_is_diff': request.scene.robot_state.is_diff,
                'attached_object_count': len(request.scene.robot_state.attached_collision_objects),
                'world_object_count': len(objects),
                'world_object_category_counts': dict(Counter(category(key) for key in objects)),
                'targets': targets, 'target_geometry_sha256': sha(encoded(targets)),
                'payload_geometry_sha256': sha(encoded(payload_geometry)),
                'target_field_sha256': {key: sha(encoded(value)) for key, value in targets.items()},
                'verdict': actual, 'collision_details': collision_details,
            }
            if rejected_input:
                candidate_id = request.request_id.split(':', 1)[1]
                row['trace_exact_match'] = actual == trace_rejects[candidate_id]
                row['diagnostic_request_sha_matches'] = diagnostic['request_sha256'] == sha(raw)
                row['diagnostic_identity_matches'] = all(getattr(request, key) == diagnostic[key]
                    for key in ('request_id', 'snapshot_id', 'model_sha256'))
            else:
                endpoint, endpoint_record = endpoint_records[request.request_id]
                row['endpoint_diagnostic_file'] = str(runtime / endpoint_record['file'])
                row['endpoint_diagnostic_exact_match'] = actual == {key: endpoint[key] for key in actual}
                row['diagnostic_request_sha_matches'] = endpoint['request_sha256'] == sha(raw)
                row['diagnostic_identity_matches'] = all(getattr(request, key) == endpoint[key]
                    for key in ('request_id', 'snapshot_id', 'model_sha256'))
                response, response_record = responses[request.request_id]
                row['native_response'] = {
                    'file': str(runtime / response_record['file']), 'sha256': response_record['sha256'],
                    'identity_matches': all(getattr(request, key) == getattr(response, key)
                        for key in ('request_id', 'snapshot_id', 'model_sha256')),
                    'complete': response.complete, 'reason': response.reason,
                    'pick_branch_count': len(response.pick_branches), 'place_branch_count': len(response.place_branches)}
            handle.write(json.dumps(row, separators=(',', ':')) + '\n')
            handle.flush()
            rows.append(row)
            if len(rows) % 50 == 0:
                print(json.dumps({'progress_requests': len(rows), 'wall_s': time.time() - start}), flush=True)

    negatives = [row for row in rows if row['boundary'] == 'local_prefilter_request']
    positives = [row for row in rows if row['boundary'] == 'local_request']
    collisions = [collision for row in rows for collision in row['collision_details']]
    failures = []
    for row in rows:
        for key in ('candidate_diagnostic_exact_match', 'diagnostic_request_sha_matches',
                    'diagnostic_identity_matches', 'trace_exact_match', 'endpoint_diagnostic_exact_match'):
            if key in row and not row[key]:
                failures.append({'request_id': row['request_id'], 'failure': key})
        if row['rejected'] != (row['boundary'] == 'local_prefilter_request'):
            failures.append({'request_id': row['request_id'], 'failure': 'rejection_mismatch'})
        if 'native_response' in row:
            response = row['native_response']
            if not (response['identity_matches'] and response['complete']
                    and response['pick_branch_count'] > 0 and response['place_branch_count'] > 0):
                failures.append({'request_id': row['request_id'], 'failure': 'native_control_has_no_complete_local_branches'})
    scene_fields = ('scene_cdr_sha256', 'world_cdr_sha256', 'acm_cdr_sha256',
                    'scene_fields_sha256', 'world_fields_sha256', 'acm_fields_sha256', 'robot_state_fields_sha256',
                    'target_geometry_sha256', 'payload_geometry_sha256', 'snapshot_id', 'model_sha256')
    category_groups = Counter(tuple(sorted(set(c['object_category'] for c in row['collision_details'])))
                              for row in negatives)
    phase_groups = Counter(tuple(sorted(set(c['phase'] for c in row['collision_details'])))
                           for row in negatives)
    timing = sorted(row['prefilter_elapsed_s'] for row in rows)
    summary = {
        'passed': not failures and len(negatives) == 365 and len(positives) == 13,
        'request_count': len(rows), 'rejected_request_count': len(negatives),
        'replay_rejected_count': sum(row['rejected'] for row in rows),
        'native_positive_controls': len(positives),
        'native_positive_false_rejections': sum(row['rejected'] for row in positives),
        'exact_candidate_diagnostic_matches': sum(row['candidate_diagnostic_exact_match'] for row in rows),
        'exact_rejected_trace_matches': sum(row['trace_exact_match'] for row in negatives),
        'exact_endpoint_diagnostic_matches': sum(row['endpoint_diagnostic_exact_match'] for row in positives),
        'positive_candidate_diagnostic_snapshot_differences': sum(not row['candidate_diagnostic_snapshot_matches'] for row in positives),
        'collision_witness_count': len(collisions),
        'collision_category_counts': dict(Counter(c['object_category'] for c in collisions)),
        'collision_phase_counts': dict(Counter(c['phase'] for c in collisions)),
        'request_collision_category_sets': {','.join(key): value for key, value in category_groups.items()},
        'request_collision_phase_sets': {','.join(key): value for key, value in phase_groups.items()},
        'collision_object_id_counts': dict(Counter(c['object_id'] for c in collisions)),
        'sat_margin_m': {'min': min(c['sat_margin_m'] for c in collisions),
                         'max': max(c['sat_margin_m'] for c in collisions)},
        'payload_inset_m': {'min': min(c['payload_inset_m'] for c in collisions),
                            'max': max(c['payload_inset_m'] for c in collisions)},
        'unique_counts_all_requests': {key: len({row[key] for row in rows}) for key in scene_fields},
        'unique_counts_rejected_requests': {key: len({row[key] for row in negatives}) for key in scene_fields},
        'unique_counts_native_positive_controls': {key: len({row[key] for row in positives}) for key in scene_fields},
        'target_field_unique_counts': {key: len({row['target_field_sha256'][key] for row in rows})
                                     for key in rows[0]['targets']},
        'world_object_count_distribution': dict(Counter(row['world_object_count'] for row in rows)),
        'world_object_category_counts': rows[0]['world_object_category_counts'],
        'checked_boxes_distribution': dict(Counter(row['verdict']['checked_boxes'] for row in rows)),
        'deferred_objects_distribution': dict(Counter(row['verdict']['deferred_objects'] for row in rows)),
        'prefilter_timing_s': {'sum': sum(timing), 'median': timing[len(timing)//2],
                               'p95': timing[int(.95 * len(timing))], 'max': max(timing)},
        'elapsed_wall_s': time.time() - start, 'failures': failures,
        'scored_runs': 0, 'new_native_rpcs': 0, 'ros_nodes_started': 0, 'gazebo_starts': 0,
        'limitation': 'Necessary collision proof for these exact submitted fixed targets only; neither continuous-space infeasibility nor full-scene collision-free or capacity certification.',
    }
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    (OUT / 'witness_objects.json').write_text(json.dumps(witness_objects, indent=2) + '\n')
    file_sources = [source, PRODUCT / 'src/luggage_planning/test/test_joint_operation_target_geometry_prefilter.py',
                    Path(__file__), CAPTURE / 'capture.json', CAPTURE / 'prepare_boundaries_terminal.jsonl',
                    CAPTURE / 'trace.json', OUT / 'controls.log', OUT / 'controls.xml']
    manifest = {
        'product_revision': revision,
        'product_dirty_count': len(subprocess.check_output(['git', '-C', str(PRODUCT), 'status', '--porcelain'], text=True).splitlines()),
        'source_exactly_matches_revision': True,
        'start_utc': datetime.fromtimestamp(start, timezone.utc).isoformat(),
        'end_utc': datetime.now(timezone.utc).isoformat(),
        'environment': {'python': sys.version, 'platform': platform.platform(), 'numpy': np.__version__,
                        'pythonpath': os.environ.get('PYTHONPATH'), 'prefilter_loaded_from': str(source)},
        'input_policy': 'Only terminal request CDRs, their preserved diagnostics/responses and trace feed replay; no future box sequence, catalog, scene regeneration or native planner invocation.',
        'files': [{'path': str(path), 'bytes': path.stat().st_size, 'sha256': sha(path.read_bytes())} for path in file_sources],
        'boundary_inputs': [{'path': path, **record} for path, record in sorted(used_inputs.items())],
        'artifacts': [{'path': str(path), 'bytes': path.stat().st_size, 'sha256': sha(path.read_bytes())}
                      for path in (OUT / 'requests.jsonl', OUT / 'summary.json', OUT / 'witness_objects.json')],
        'capture_complete': True, 'replay_possible': True, 'teardown': 'No live stack started.',
    }
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({key: value for key, value in summary.items() if key != 'collision_object_id_counts'}, indent=2))
    assert summary['passed'], failures


if __name__ == '__main__':
    main()
