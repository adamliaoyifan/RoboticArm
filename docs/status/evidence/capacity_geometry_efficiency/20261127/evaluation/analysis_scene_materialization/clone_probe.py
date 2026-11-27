#!/usr/bin/env python3
"""One bounded, offline clone comparison; no ROS node or native request.

Controls run before opening the archived request. This tests an alternative
message-copy mechanism, not a new scene policy or a whole candidate pipeline.
"""
import argparse
import copy
import gzip
import hashlib
import json
from pathlib import Path
import platform
import time

from geometry_msgs.msg import Pose
from luggage_msgs.srv import CheckGraspLocalPaths
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from shape_msgs.msg import SolidPrimitive


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def wire_clone(scene):
    return deserialize_message(serialize_message(scene), PlanningScene)


def controls():
    scene = PlanningScene(name='unloaded-control', robot_model_name='synthetic')
    pose = Pose()
    pose.orientation.w = 1.
    obj = CollisionObject(id='neighbour')
    obj.header.frame_id = 'world'
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.3, .4, .5])]
    obj.primitive_poses = [pose]
    scene.world.collision_objects = [obj]
    scene.robot_state.joint_state.name = ['q']
    scene.robot_state.joint_state.position = [.7]
    scene.allowed_collision_matrix.entry_names = ['neighbour']
    scene.allowed_collision_matrix.entry_values = [AllowedCollisionEntry(enabled=[False])]
    raw = serialize_message(scene)
    a, b = copy.deepcopy(scene), wire_clone(scene)
    assert serialize_message(a) == serialize_message(b) == raw
    for value in (a, b):
        value.world.collision_objects[0].primitive_poses[0].position.x = 1.
        value.robot_state.joint_state.position[0] = 2.
        value.allowed_collision_matrix.entry_values[0].enabled[0] = True
        assert serialize_message(scene) == raw
    assert serialize_message(a) == serialize_message(b) != raw
    retained = wire_clone(scene)
    second = wire_clone(scene)
    second.world.collision_objects.clear()
    assert serialize_message(retained) == raw
    assert serialize_message(scene) == raw
    return ['wire_parity', 'world_mutation_isolated', 'robot_mutation_isolated',
            'acm_mutation_isolated', 'copies_independent', 'input_unchanged']


def measure(scene, copier):
    started = time.perf_counter_ns()
    cpu_start = time.process_time_ns()
    result = copier(scene)
    cpu_ns = time.process_time_ns() - cpu_start
    elapsed_ns = time.perf_counter_ns() - started
    return result, {'wall_ns': elapsed_ns, 'cpu_ns': cpu_ns}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--request', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    qualified = controls()
    stored = args.request.read_bytes()
    raw = gzip.decompress(stored) if args.request.suffix == '.gz' else stored
    request = deserialize_message(raw, CheckGraspLocalPaths.Request)
    scene = request.scene
    before = serialize_message(scene)
    old, old_time = measure(scene, copy.deepcopy)
    new, new_time = measure(scene, wire_clone)
    old_raw, new_raw = serialize_message(old), serialize_message(new)
    repeat_raw = serialize_message(scene)
    # Preserve every comparison before asserting: semantic equality does not
    # prove that this serializer emits identical alignment padding.
    for label, data in [('input', before), ('input_repeat', repeat_raw),
                        ('deepcopy', old_raw), ('cdr_round_trip', new_raw)]:
        target = args.output.with_name(args.output.stem + '_' + label + '.cdr')
        with target.open('xb') as stream:
            stream.write(data)
    comparison = {
        'field_parity': old == new == scene,
        'wire_parity': old_raw == new_raw == before,
        'unchanged_input_repeat_wire_equal': repeat_raw == before,
        'differences': {name: {'bytes': len(data), 'sha256': digest(data),
                              'different_offsets': [i for i, (a, b) in
                                  enumerate(zip(before, data)) if a != b]}
                        for name, data in [('deepcopy', old_raw), ('cdr_round_trip', new_raw),
                                           ('input_repeat', repeat_raw)]},
        'deepcopy': old_time, 'cdr_round_trip': new_time,
        'script_sha256': digest(Path(__file__).read_bytes()),
    }
    with args.output.with_suffix('.comparison.json').open('x') as stream:
        json.dump(comparison, stream, indent=2)
    assert comparison['field_parity']
    assert comparison['wire_parity']
    # Verify that both mechanisms still own their mutable nested messages.
    assert scene.world.collision_objects
    old.world.collision_objects[0].id = 'old-copy-only'
    new.world.collision_objects[0].id = 'new-copy-only'
    assert serialize_message(scene) == before
    report = {
        'schema': 'phase-scene-clone-probe-v1', 'controls': qualified,
        'scope': 'one archived local-query scene; copy operation only',
        'repetitions_per_mode': 1, 'order': ['deepcopy', 'cdr_round_trip'],
        'python': platform.python_version(), 'platform': platform.platform(),
        'request': str(args.request.resolve()), 'stored_sha256': digest(stored),
        'request_sha256': digest(raw), 'request_id': request.request_id,
        'snapshot_id': request.snapshot_id, 'scene_sha256': digest(before),
        'scene_bytes': len(before), 'objects': len(scene.world.collision_objects),
        'mesh_vertices': sum(len(mesh.vertices) for obj in scene.world.collision_objects
                             for mesh in obj.meshes),
        'mesh_triangles': sum(len(mesh.triangles) for obj in scene.world.collision_objects
                              for mesh in obj.meshes),
        'deepcopy': old_time, 'cdr_round_trip': new_time,
        'field_parity': True, 'wire_parity': True, 'input_unchanged': True,
        'script_sha256': digest(Path(__file__).read_bytes()),
        'limitations': ['Not a phase-builder parity test',
                       'Not a full-candidate or live speedup measurement',
                       'One sample per mode, same host as ongoing live case'],
    }
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2)
        stream.write('\n')
    print(json.dumps({'controls': len(qualified), 'objects': report['objects'],
                      'deepcopy': old_time, 'cdr_round_trip': new_time,
                      'wire_parity': True}))


if __name__ == '__main__':
    main()
