"""Derive offline cargo authorities from recorded measured attachments.

This is a counterfactual map/scene composition, not a fabricated observer RPC.
Sensor cells and physical collision boxes remain byte-for-byte original. Only
the explicit authority references are added. It cannot authorize live motion.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def recorded_authority(execution, cases, inputs):
    from rclpy.serialization import deserialize_message
    from moveit_msgs.srv import ApplyPlanningScene
    from luggage_msgs.srv import VacuumCommandV2
    from luggage_description.payload_geometry.transport import geometry_from_message
    from luggage_description.payload_geometry.phase_geometry import carried_geometry, PlacedGeometry
    from luggage_description.payload_geometry.transforms import invert_transform, compose_transform
    from luggage_planning.placement_prior.cargo_scene import validate_object

    manifest = execution / 'manifest.json'
    rows = json.loads(manifest.read_text())['records']
    inputs.append(dict(path=str(manifest), stored_sha256=sha256(manifest.read_bytes())))

    def read(suffix):
        found = [row for row in rows if row['file'].endswith(suffix)]
        if len(found) != 1:
            raise ValueError('UNIQUE_RECORDED_BOUNDARY_REQUIRED:' + suffix)
        row = found[0]
        path = execution / row['file']
        stored = path.read_bytes()
        raw = gzip.decompress(stored)
        if sha256(raw) != row['sha256']:
            raise ValueError('RECORDED_BOUNDARY_HASH_MISMATCH')
        inputs.append(dict(path=str(path), raw_sha256=sha256(raw), stored_sha256=sha256(stored)))
        return raw

    actual = deserialize_message(read('_confirm_attachment_response.gz'), VacuumCommandV2.Response)
    if not actual.success or not actual.has_measured_attachment:
        raise ValueError('ACTUAL_MEASURED_ATTACHMENT_REQUIRED')
    attachment = geometry_from_message(actual.conservative_geometry)
    measured = json.loads(read('_stationary_attachment_evidence.gz'))
    case = next(row for row in cases if row['request_id'] == measured['request_id'])
    if (measured['geometry_sha256'] != attachment.digest()
            or measured['generation'] != case['generation']
            or measured['box_acquisition_stamp_ns'] != case['stamp_ns']):
        raise ValueError('MEASURED_BINDING_MISMATCH')
    final = deserialize_message(read('_finalize_owned_world_request.gz'), ApplyPlanningScene.Request)
    objects = [obj for obj in final.scene.world.collision_objects
               if obj.id.startswith('joint-operation-placed:') and obj.operation == obj.ADD]
    if len(objects) != 1:
        raise ValueError('ONE_FINALIZED_OBJECT_REQUIRED')
    obj = objects[0]

    def pose(value, legacy=False):
        p = (value.position.x, value.position.y, value.position.z)
        q = (value.orientation.x, value.orientation.y, value.orientation.z, value.orientation.w)
        if legacy and p == (0., 0., 0.) and q == (0., 0., 0., 0.):
            q = (0., 0., 0., 1.)
        return p, q

    collision = compose_transform(*pose(obj.pose, True), *pose(obj.primitive_poses[0]))
    nominal = compose_transform(*collision, *invert_transform(
        *attachment.conservative_pose_at_box((0., 0., 0.), (0., 0., 0., 1.))))
    geometry = carried_geometry(attachment, object_id=obj.id, measurement_id=case['observation_id'])
    geometry = geometry.retain_after_release('release_pending').retain_after_release('placed_retained')
    world = PlacedGeometry(geometry, 'world', *nominal)
    validate_object(obj, world)
    return world


def apply_frozen_authorities(path, manifest_bytes, case_index, baseline, world_from_container):
    """Validate the derived file against original physical scene before tagging."""
    from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
    from luggage_planning.placement_prior.cargo_scene import validate_object, collision_object
    document = json.loads(path.read_text())
    if (document['schema'] != 'canonical-preparation-inputs-v1'
            or document['input_manifest_sha256'] != sha256(manifest_bytes)):
        raise ValueError('CANONICAL_INPUT_MANIFEST_MISMATCH')
    case = document['cases'][case_index]
    objects = {obj.id: obj for obj in baseline.world.collision_objects
               if obj.id.startswith('joint-operation-placed:')}
    expected = set()
    for pair in case['authorities']:
        world = PlacedGeometry.from_record(pair['world'])
        container = PlacedGeometry.from_record(pair['container'])
        if world.geometry != container.geometry or world.geometry.object_id in expected:
            raise ValueError('CANONICAL_INPUT_AUTHORITY_MISMATCH')
        expected.add(world.geometry.object_id)
        obj = objects[world.geometry.object_id]
        validate_object(obj, world)
        validate_object(obj, container.transformed('world', *world_from_container))
        obj.type = collision_object(world).type
    if expected != set(objects):
        raise ValueError('CANONICAL_INPUT_CARGO_COVERAGE_MISMATCH')
    return tuple(json.dumps(pair['container'], sort_keys=True) for pair in case['authorities'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--runtime', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    from preparation_replay_fixture import build_fixture
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
    from luggage_description.payload_geometry.transforms import invert_transform
    from luggage_planning.placement_prior.cargo_scene import validate_object
    from scipy.spatial.transform import Rotation
    manifest_bytes = (args.inputs / 'manifest.json').read_bytes()
    manifest = json.loads(manifest_bytes)
    if not manifest['capture_complete'] or manifest['errors']:
        raise ValueError('COMPLETE_ORIGINAL_INPUT_REQUIRED')
    inputs, authorities = [], {}
    for directory in sorted((args.runtime / 'execution').iterdir()):
        if directory.is_dir() and '_skip_' not in directory.name:
            world = recorded_authority(directory, manifest['cases'], inputs)
            if world.geometry.object_id in authorities:
                raise ValueError('DUPLICATE_FINALIZED_OBJECT')
            authorities[world.geometry.object_id] = world
    cases = []
    for index in range(len(manifest['cases'])):
        fixture = build_fixture(args.inputs, manifest, index)
        scene_file = Path(fixture['launch']['resolved']['scene_tf_config'])
        translation, rpy = world_transform(load_scene_tf_config(scene_file), 'container_link')
        inverse = invert_transform(translation, Rotation.from_euler('xyz', rpy).as_quat())
        pairs = []
        for obj in fixture['baseline'].world.collision_objects:
            if obj.id.startswith('joint-operation-placed:'):
                world = authorities[obj.id]
                validate_object(obj, world)
                pairs.append(dict(world=world.record(), container=world.transformed('container_link', *inverse).record()))
        cases.append(dict(case_index=index, request_id=fixture['request'].request_id, authorities=pairs))
    result = dict(schema='canonical-preparation-inputs-v1', input_manifest_sha256=sha256(manifest_bytes),
        scope='Offline derived authority composition; unchanged original sensor data and physical boxes; no settled qualification or live authorization',
        source_inputs=inputs, cases=cases)
    with args.output.open('x') as output:
        output.write(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(output=str(args.output), sha256=sha256(args.output.read_bytes()),
                         cargo_counts=[len(case['authorities']) for case in cases])))


if __name__ == '__main__':
    main()
