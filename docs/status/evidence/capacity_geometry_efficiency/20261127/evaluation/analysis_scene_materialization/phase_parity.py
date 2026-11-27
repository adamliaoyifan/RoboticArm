#!/usr/bin/env python3
"""One old/new phase-builder comparison on a declared reconstructed baseline.

This is a new diagnostic after clone_probe's wire-parity failure, not a rerating
of that failed check. Full decoded fields, ownership and immutable retained CDR
are the controls; serialized hashes still identify each actual output exactly.
"""
import argparse
from dataclasses import asdict
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

from luggage_msgs.srv import CheckGraspLocalPaths
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from luggage_description.payload_geometry.attachment_geometry import AttachmentGeometry
from luggage_description.payload_geometry.payload_envelope import PayloadEnvelope, EnvelopeLimits
from luggage_planning.placement_prior.contracts import Snapshot, Transform


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    value = importlib.util.module_from_spec(spec)
    sys.modules[name] = value
    spec.loader.exec_module(value)
    return value


def pose(value):
    return Transform((value.position.x, value.position.y, value.position.z),
                     (value.orientation.x, value.orientation.y,
                      value.orientation.z, value.orientation.w))


def timed(builder, snapshot, arguments):
    start = time.perf_counter_ns()
    cpu = time.process_time_ns()
    result = builder(snapshot, **arguments)
    return result, {'cpu_ns': time.process_time_ns() - cpu,
                    'wall_ns': time.perf_counter_ns() - start}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('old_source', 'new_source', 'request', 'trace', 'output'):
        p.add_argument('--' + name.replace('_', '-'), required=True, type=Path)
    args = p.parse_args()
    args.output.mkdir(exist_ok=False)
    old = module(args.old_source, 'phase_parity_old')
    new = module(args.new_source, 'phase_parity_new')
    # The focused controls are separate pytest evidence; loading these modules
    # creates no node, live scene owner, ROS client or planning backend.
    stored = args.request.read_bytes()
    raw = gzip.decompress(stored)
    query = deserialize_message(raw, CheckGraspLocalPaths.Request)
    rows = json.loads(args.trace.read_text())
    bound = [r for r in rows if isinstance(r, list) and r and
             r[0] == 'bound_placement_admission' and query.request_id.endswith(':' + r[1])]
    assert bound, 'request has no archived binding'
    assert len({json.dumps(r[2]['admission_inputs'], sort_keys=True) for r in bound}) == 1
    inputs = bound[0][2]['admission_inputs']
    geometry_data = dict(inputs['attachment'])
    expected = geometry_data.pop('digest')
    envelope = dict(geometry_data.pop('conservative'))
    envelope['limits'] = EnvelopeLimits(**envelope['limits'])
    for key in ('dimensions_wdh', 't_tcp_box_translation', 't_tcp_box_quaternion_xyzw'):
        envelope[key] = tuple(envelope[key])
    geometry = AttachmentGeometry(**geometry_data, conservative=PayloadEnvelope(**envelope))
    assert geometry.digest() == expected
    pick = Transform(*geometry.box_pose_at_conservative(*as_pose(pose(query.pick_box_world))))
    release = Transform(*geometry.box_pose_at_conservative(*as_pose(pose(query.place_box_world))))
    container_release = Transform(**inputs['release_box_pose_container'])
    world_from_container = release.compose(container_release.inverse())
    settled = world_from_container.compose(Transform(**inputs['settled_box_pose_container']))
    # query.scene is the checker's unloaded scene after removing its owned
    # pickup object, not a claim to recover the original private baseline CDR.
    baseline = serialize_message(query.scene)
    snapshot = Snapshot('reconstructed-local-query-baseline', inputs['map_revision'],
        inputs['geometry_hash'], query.model_sha256, world_from_container,
        b'not-consumed-by-phase-builder', baseline)
    arguments = dict(pickup_object_id='phase-parity-owned-payload', geometry=geometry,
                     world_from_pick_box=pick, world_from_settled_box=settled)
    a, old_time = timed(old.build_operation_scenes, snapshot, arguments)
    b, new_time = timed(new.build_operation_scenes, snapshot, arguments)
    details = []
    for phase in ('pick', 'carry', 'retreat'):
        left, right = a.for_phase(phase), b.for_phase(phase)
        lmsg = deserialize_message(left.scene_cdr, PlanningScene)
        rmsg = deserialize_message(right.scene_cdr, PlanningScene)
        (args.output / (phase + '_old.cdr')).write_bytes(left.scene_cdr)
        (args.output / (phase + '_new.cdr')).write_bytes(right.scene_cdr)
        details.append({'phase': phase, 'full_field_parity': lmsg == rmsg,
                        'wire_parity': left.scene_cdr == right.scene_cdr,
                        'old_sha256': sha(left.scene_cdr), 'new_sha256': sha(right.scene_cdr)})
        assert left.scene_content_hash == sha(left.scene_cdr)
        assert right.scene_content_hash == sha(right.scene_cdr)
    for result in (a, b):
        old.validate_phase_payloads([deserialize_message(result.for_phase(p).scene_cdr, PlanningScene)
                                    for p in ('pick', 'carry', 'retreat')], **arguments)
    assert snapshot.scene_cdr == baseline
    report = {
        'scope': 'one local-query-derived baseline, actual archived payload/targets; no native planning',
        'phase_results': details, 'old': old_time, 'new': new_time,
        'sample_count_per_mode': 1, 'order': ['old', 'new'],
        'objects': len(query.scene.world.collision_objects),
        'geometry_digest': expected, 'candidate_id': bound[0][1],
        'request_id': query.request_id, 'input_unchanged': True,
        'phase_payload_validation': True,
        'inputs': {str(path.resolve()): sha(path.read_bytes()) for path in
                   (args.old_source, args.new_source, args.request, args.trace, Path(__file__))},
        'limitations': ['baseline reconstructed from local query, not original baseline bytes',
                       'not an online latency or capacity measurement',
                       'wire equality recorded separately; earlier wire-parity failures retained'],
    }
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    assert all(row['full_field_parity'] for row in details)
    print(json.dumps({'phases': details, 'old': old_time, 'new': new_time}))


def as_pose(value):
    return value.translation, value.quaternion_xyzw


if __name__ == '__main__':
    main()
