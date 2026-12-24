"""Read-only verification of one P13 release against the isolated observer and MoveIt."""
from dataclasses import asdict
from hashlib import sha256
import json
import math
import time

from scipy.spatial.transform import Rotation

from luggage_description.payload_geometry.phase_geometry import PlacedGeometry, carried_geometry
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
from luggage_mapping.source import map_source_from_message, source_lifecycle_progress
from luggage_perception.frozen_suction_service import binding_from_message
from luggage_planning.deploy.newton_ports import MapReceipt
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OperationIdentity
from luggage_planning.joint_operation.release_coverage import release_coverage
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.placement_prior.cargo_scene import AUTHORITY_DB
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot


def checked_plan(request, message, checked, original_digest):
    """Only the Prepare owner knows the opaque snapshot ID, covered by its checked seal."""
    source = map_source_from_message(checked.map_source)
    frozen = binding_from_message(checked.frozen_observation)
    if (checked.current is not True or not request.robot_state_stamp_valid
            or source.producer != 'observer' or source.epoch != request.expected_map_epoch
            or source.map_revision != request.expected_map_revision or source.geometry_hash != request.geometry_hash
            or (frozen.request_id, frozen.observation_id, frozen.generation) !=
               (request.request_id, request.observation_id, request.generation)
            or not frozen.retention_id or tuple(message.start_joints) != tuple(request.start_joints)):
        raise ValueError('PREPARE_IDENTITY_MISMATCH')
    identity = OperationIdentity(request.request_id, source.scene_revision, message.snapshot_id,
        request.geometry_hash, request.expected_model_sha256, source.map_revision, request.observation_id,
        frozen.stamp_ns, request.robot_state_stamp_ns, frozen.box_id, request.generation, frozen.contact_model_hash)
    return operation_plan_from_message(message, identity, original_digest), source, frozen


def retained(plan, container):
    """Ideal attachment retains the entire conservative envelope, without shrinking it."""
    carried = carried_geometry(plan.predicted_attachment, object_id='joint-operation-placed:' + plan.plan_digest,
                               measurement_id=plan.identity.observation_id)
    geometry = carried.retain_after_release('release_pending').retain_after_release('placed_retained')
    pose = container.inverse().compose(plan.world_from_settled_box)
    return PlacedGeometry(geometry, 'container_link', pose.translation, pose.quaternion_xyzw)


def release_stamp(result, plan, original, clock_origin_ns):
    """Bind the two actual controller barriers to one plan and one simulation clock."""
    events = result['events']
    if (result['plan_digest'] != plan.plan_digest or result['holding'] is not False
            or [event['event'] for event in events] != ['attached', 'released']
            or type(clock_origin_ns) is not int or clock_origin_ns < 0
            or not all(math.isfinite(event['t_s']) for event in events)
            or not 0 <= events[0]['t_s'] < events[1]['t_s'] <= result['clock_s']
            or not any(row['t_s'] == events[1]['t_s'] and row['phase'] == 'retreat'
                       and row['holding'] is False for row in result['feedback'])):
        raise ValueError('UNBOUND_RELEASE_EVENT')
    stamp = clock_origin_ns + round(events[1]['t_s'] * 1e9)
    if stamp <= max(original.last_integrated_stamp_ns, plan.identity.robot_state_stamp_ns):
        raise ValueError('RELEASE_CLOCK_MISMATCH')
    return stamp


def verify_release(captured, scene, plan, original, container, earliest_stamp_ns, record, *, margins=(0., 0.)):
    """Verify measured top, complete volume, retained version and independently published boxes."""
    source = captured.source
    if (captured.volume.source != source
            or (original.scene_revision, original.map_revision, original.geometry_hash) !=
               (plan.identity.scene_revision, plan.identity.map_revision, plan.identity.geometry_hash)
            or not source_lifecycle_progress(original, source) or source.map_revision <= original.map_revision
            or source.observed_revision <= original.observed_revision
            or source.last_integrated_stamp_ns < earliest_stamp_ns
            or captured.surface.record()['request_id'] != plan.identity.request_id):
        raise ValueError('STALE_RELEASE_OBSERVATION')
    if scene.robot_state.attached_collision_objects:
        raise ValueError('RELEASE_SCENE_STILL_ATTACHED')
    expected = retained(plan, container)
    target = Transform(expected.nominal_translation, expected.nominal_quaternion_xyzw)
    coverage = release_coverage(captured.surface.record(), target, plan.predicted_attachment.measured_dimensions_wdh)
    record('coverage', coverage)
    if not coverage['accepted']:
        raise ValueError('RELEASE_TOP_NOT_OBSERVED')
    cargo = {}
    for row in captured.volume.cargo_geometry_json:
        item = PlacedGeometry.from_record(json.loads(row))
        if item.frame_id != 'container_link' or item.geometry.object_id in cargo:
            raise ValueError('INVALID_OBSERVED_CARGO')
        cargo[item.geometry.object_id] = item.state_digest()
    if cargo.get(expected.geometry.object_id) != expected.state_digest():
        raise ValueError('RELEASE_CARGO_NOT_RETAINED')
    published = {}
    seen = set()
    for obj in scene.world.collision_objects:
        if obj.id in seen:
            raise ValueError('DUPLICATE_RELEASE_SCENE_OBJECT')
        seen.add(obj.id)
        if obj.type.db == AUTHORITY_DB:
            published[obj.id] = PlacedGeometry.from_record(json.loads(obj.type.key)).geometry.digest()
    # compose_cargo checks metadata, exact world poses, dimensions, and missing/extra versions.
    snapshot = build_private_snapshot(captured.surface, scene, plan.identity.model_sha256, container,
        collision_margin_m=margins[0], vertical_collision_margin_m=margins[1], volume=captured.volume)
    if set(published) != set(cargo):
        raise ValueError('RELEASE_CARGO_PUBLICATION_INCOMPLETE')
    receipt = MapReceipt(source.epoch, source.map_revision, source.last_integrated_stamp_ns,
                         source.content_sha256, cargo)
    record('admitted', dict(map=asdict(receipt), published_geometry=published,
                            scene_sha256=snapshot.scene_content_hash))
    # Publication has now been independently matched to each complete container-frame state.
    return receipt, {key: cargo[key] for key in published}, snapshot


class ReleaseObserver:
    """Private simulation graph only. No map or scene mutation."""
    def __init__(self, ports, pinned, deadline):
        from moveit_msgs.srv import GetPlanningScene
        from luggage_msgs.srv import ValidateRouteV2
        from rcl_interfaces.srv import GetParameters
        spec = ports.scenario
        if (type(spec['clock_origin_ns']) is not int or spec['clock_origin_ns'] < 0
                or type(spec['settle_ns']) is not int or spec['settle_ns'] <= 0):
            raise ValueError('SIMULATION_CLOCK_AND_SETTLING_INTERVAL_REQUIRED')
        names = ['collision_margin_m', 'vertical_collision_margin_m', 'velocity_scale', 'acceleration_scale']
        params = ports._call(ports.parameters, GetParameters.Request(names=names), deadline)
        from rcl_interfaces.msg import ParameterType
        if len(params.values) != len(names) or any(p.type != ParameterType.PARAMETER_DOUBLE for p in params.values):
            raise ValueError('RETURN_POLICY_PARAMETERS_REQUIRED')
        horizontal, vertical, velocity, acceleration = [p.double_value for p in params.values]
        if (not all(math.isfinite(p.double_value) for p in params.values)
                or min(horizontal, vertical) < 0 or min(velocity, acceleration) <= 0):
            raise ValueError('INVALID_RETURN_POLICY')
        self.margins, self.scales = (horizontal, vertical), (velocity, acceleration)
        for key in ('scene', 'observer_geometry', 'observer_config'):
            pinned(spec[key])
        config = load_scene_tf_config(spec['scene']['path'])
        xyz, rpy = world_transform(config, 'container_link')
        self.container = Transform(xyz, tuple(Rotation.from_euler('xyz', rpy).as_quat()))
        self.static = StaticWorldAdmission(config, self.container)
        self.ports = ports
        self.scene = ports.node.create_client(GetPlanningScene, '/get_planning_scene')
        self.route = ports.node.create_client(ValidateRouteV2, '/validate_route_v2')
        observer = ObserverConfiguration.load(spec['observer_geometry']['path'], spec['observer_config']['path'])
        self.map = ObserverSnapshotPort(ports.node, configuration=observer, call=ports._call,
                                        wait_for_release=ports.executor.spin_until_future_complete,
                                        canonical_geometry=True)

    def _scene(self, deadline):
        from moveit_msgs.srv import GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents as C
        request = GetPlanningScene.Request()
        request.components.components = (C.SCENE_SETTINGS | C.ROBOT_STATE | C.ROBOT_STATE_ATTACHED_OBJECTS
            | C.WORLD_OBJECT_NAMES | C.WORLD_OBJECT_GEOMETRY | C.OCTOMAP | C.TRANSFORMS
            | C.ALLOWED_COLLISION_MATRIX | C.LINK_PADDING_AND_SCALING)
        return self.static.admit(self.ports._call(self.scene, request, deadline).scene)

    def observe(self, plan, original, result, deadline):
        from rclpy.serialization import serialize_message
        folder, spec = self.ports.folder, self.ports.scenario
        stamp = release_stamp(result, plan, original, spec['clock_origin_ns'])
        settle = spec['settle_ns']

        def record(name, row):
            (folder / (name + '.json')).write_text(json.dumps(row, allow_nan=False, sort_keys=True))

        record('release', dict(request_id=plan.identity.request_id, plan_digest=plan.plan_digest,
            release_stamp_ns=stamp, earliest_stamp_ns=stamp+settle,
            control_sha256=sha256((folder/'control.json').read_bytes()).hexdigest()))
        while True:
            if self.ports.cancelled() or time.monotonic() >= deadline:
                raise TimeoutError('RELEASE_OBSERVATION_UNAVAILABLE')
            captured = self.map.capture(scene_revision=original.scene_revision, request_id=plan.identity.request_id,
                expected_epoch=original.epoch, expected_revision=None, deadline=deadline)
            if captured.source.last_integrated_stamp_ns >= stamp + settle:
                break
            time.sleep(.02)
        record('release_source', asdict(captured.source))
        (folder/'surface.cdr').write_bytes(captured.surface.surface_cdr)
        (folder/'surface.json').write_bytes(captured.surface.record_json)
        (folder/'confirmation.json').write_bytes(captured.surface.confirmation_json)
        (folder/'states.bin').write_bytes(captured.volume.states)
        (folder/'evidence_sources.bin').write_bytes(captured.volume.evidence_sources)
        record('volume', dict(resolution_m=captured.volume.resolution_m,
            origin_container=captured.volume.origin_container, dimensions_xyz=captured.volume.dimensions_xyz,
            cargo_sensor_free_indices=captured.volume.cargo_sensor_free_indices))
        record('release_cargo', list(captured.volume.cargo_geometry_json))
        scene = self._scene(deadline)
        (folder/'scene.cdr').write_bytes(serialize_message(scene))
        receipt, published, self.snapshot = verify_release(captured, scene, plan, original, self.container,
                                                          stamp + settle, record, margins=self.margins)
        self.captured = captured
        return receipt, published

    def require_current(self, deadline):
        if not self.map.current(self.captured.source, deadline=deadline):
            raise ValueError('RETURN_SOURCE_NO_LONGER_CURRENT')
        current = build_private_snapshot(self.captured.surface, self._scene(deadline), self.snapshot.model_hash,
            self.container, collision_margin_m=self.margins[0], vertical_collision_margin_m=self.margins[1],
            volume=self.captured.volume)
        if current.scene_content_hash != self.snapshot.scene_content_hash:
            raise ValueError('RETURN_SCENE_CHANGED')
