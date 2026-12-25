"""Reconstruct collision scenes from the execution-time observer and MoveIt captures."""
from collections import deque
from dataclasses import asdict, replace
from hashlib import sha256
import json
import math
import re

import numpy as np
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import GetPlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from scipy.spatial.transform import Rotation

from accept_simulation import require
from chain_records import decode_cdr, read_payload
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_mapping.observer import ObserverConfiguration
from luggage_mapping.source import (OperationMapRefresh, OperationMapSource, map_source_from_message,
                                    source_lifecycle_progress)
from luggage_msgs.srv import CheckPreparedOperationV3, PlanSnapshotJointPathV2
from luggage_planning.joint_operation.connection import validate_connection_response
from luggage_planning.joint_operation.exploration_clearance import CLEARANCE_M, proposal_snapshot
from luggage_planning.joint_operation.native_witness_cache import geometric_request_key
from luggage_planning.joint_operation.preparation_refresh import require_source_progress
from luggage_planning.joint_operation.revalidation import settled_box_from_release
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.joint_operation.scenes import PHASES, build_operation_scenes
from luggage_planning.joint_operation.tool_arm_acm_policy import TOOL_COLLISION_LINKS
from luggage_planning.motion.offline_ik import JOINTS
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash

VIEW_CLEARANCE_LIFETIME_S = 30.


def bounded_recording(folder):
    world = folder.parents[2]
    if not (world/'hello.json').is_file() or not (world/'manifest.json').is_file():
        return False
    hello = json.loads((world/'hello.json').read_bytes())
    manifest = json.loads((world/'manifest.json').read_bytes())
    bodies = hello.get('bodies')
    return ('until_saturation' not in hello and 'until_saturation' not in manifest
            and hello.get('solver') == manifest.get('engine') == 'mujoco'
            and type(bodies) is type(manifest.get('box_count')) is int and bodies == manifest['box_count'] > 0)


def observer_pages(config, lease, read_capture, scene_revision, request_id):
    from luggage_mapping.observer import ObserverSnapshotPort, admit_response, assemble_snapshot, identity_record
    from uld_occ_observer.srv import (ReadCargoGeometry, ReadSurface, ReadCells,
                                      ReadMeasuredTop, ReadElevationStatsV1)

    identity = identity_record(lease.identity)
    generation = lease.validity.generation
    cargo_request = read_capture('read_cargo_geometry_request', ReadCargoGeometry.Request)
    cargo = read_capture('read_cargo_geometry_response', ReadCargoGeometry.Response)
    require(cargo_request.handle == lease.handle, 'SATURATION_CARGO')
    admit_response(cargo, identity, generation)

    def pages(name, service, count, evidence=None):
        def fetch(**args):
            query = read_capture('observer_' + name + '_request', service.Request)
            require(query == service.Request(**args), 'SATURATION_PAGE_REQUEST')
            return read_capture('observer_' + name + '_response', service.Response)
        return ObserverSnapshotPort.read_pages(config, name, lease.handle, count, identity,
                                               generation, fetch, evidence=evidence)

    nx, ny, nz = config.dimensions_xyz
    columns = pages('read_surface', ReadSurface, nx*ny)
    evidence = bytearray()
    states = pages('read_cells', ReadCells, nx*ny*nz, evidence)
    if config.measured_top:
        tops = pages('read_measured_top', ReadMeasuredTop, nx*ny)
        for column in columns:
            present, z = tops[column['y']*nx + column['x']]
            column.update(has_measured_top=present, measured_top_z=z)
    elevation = pages('read_elevation_stats_v1', ReadElevationStatsV1, nx*ny)
    return assemble_snapshot(config, identity, generation, columns, states, scene_revision=scene_revision,
                             request_id=request_id, evidence_sources=evidence,
                             cargo_geometry_json=tuple(cargo.geometry_json),
                             cargo_sensor_free_indices=tuple(cargo.sensor_free_indices_under_cargo),
                             elevation_stats_v1=elevation)


def execution_snapshot(execution, records, config, launch, request_id, source, *, refresh=False):
    from luggage_mapping.observer import (DEFAULT_OBSERVER_MAX_AGE_MS, admit_response, declaration_only, identity_record,
                                          lease_age_admitted, release_acknowledged)
    from uld_occ_observer.srv import GetSnapshot, ReleaseSnapshot

    end = max(i for i, (name, _) in enumerate(records) if name == 'execution_capture_timing.json')
    require(not any(name.startswith(('observer_read_', 'read_cargo_geometry_')) for name, _ in records[end+1:]),
            'TOP_PAGE_ORDER')
    start = max(i for i, (name, _) in enumerate(records[:end]) if name == 'observer_get_snapshot_request')
    rows = deque((name, r) for name, r in records[start:end]
                 if name.startswith(('observer_', 'read_cargo_geometry_')))

    def take(name, schema):
        require(rows and rows[0][0] == name, 'TOP_PAGE_ORDER:' + name)
        return decode_cdr(read_payload(execution, rows.popleft()[1]), schema, 'TOP_PAGE_CDR:' + name)

    query = take('observer_get_snapshot_request', GetSnapshot.Request)
    lease = take('observer_get_snapshot_response', GetSnapshot.Response)
    identity = identity_record(lease.identity)
    admit_response(lease, identity, lease.validity.generation)
    static = launch['observer_inputs'].get('static_environment')
    require(type(static) is bool and query == GetSnapshot.Request(expected_epoch=int(source.epoch),
            max_age_ms=DEFAULT_OBSERVER_MAX_AGE_MS, allow_stale=static)
            and lease.handle and lease_age_admitted(lease, query.max_age_ms, static_environment=static)
            and lease.stale == (lease.age_ns > query.max_age_ms*10**6 and not declaration_only(identity)), 'TOP_LEASE')
    snapshot = observer_pages(config, lease, take, launch['scene_revision'], request_id)
    require(take('observer_release_request', ReleaseSnapshot.Request).handle == lease.handle
            and release_acknowledged(take('observer_release_response', ReleaseSnapshot.Response)) and not rows,
            'TOP_LEASE_RELEASE')
    timing = json.loads(read_payload(execution, records[end][1]))
    if refresh:
        require_source_progress(source, snapshot.source)
    else:
        require(snapshot.source == source, 'TOP_LEASE_SOURCE')
    require(timing['map_revision'] == snapshot.source.map_revision, 'TOP_LEASE_SOURCE')
    return snapshot


class ExecutionScenes:
    def __init__(self, folder, records, plan, model, pickup, gap):
        self.folder = folder
        self.rows = [(r['file'][6:-3], r) for r in records]
        self.plan, self.model, self.pickup, self.gap = plan, model, pickup, gap
        runtime = folder.parents[1]
        self.launch = json.loads((runtime/'launch.json').read_bytes())
        require(self.launch['scene_revision'] == plan.identity.scene_revision
                and self.launch['model_sha256'] == model.model_sha256, 'CONTROLLER_SCENE_MODEL')
        path, = (runtime/'map_owner').glob('*/geometry.yaml')
        self.config = ObserverConfiguration.load(path, path.with_name('observer.yaml'))
        require(self.config.elevation_stats.enabled
                and asdict(self.config.elevation_stats) == self.launch['elevation_stats'], 'CONTROLLER_SCENE_POLICY')
        scene = load_scene_tf_config()
        xyz, rpy = world_transform(scene, 'container_link')
        self.container = Transform(xyz, Rotation.from_euler('xyz', rpy).as_quat())
        self.static = StaticWorldAdmission(scene, self.container)
        prepared = next((r for name, r in self.rows if name == 'check_prepared_response'), None)
        require(prepared, 'CONTROLLER_PREPARED_MISSING')
        checked = decode_cdr(read_payload(folder, prepared), CheckPreparedOperationV3.Response)
        require(checked.current and checked.release_gap_m == gap, 'CONTROLLER_PREPARED')
        self.prepared = checked
        self.original = map_source_from_message(checked.map_source)
        self.previous_capture = -1
        self._view_window = None

    def _prior(self, name, end):
        for i in reversed(range(end)):
            if self.rows[i][0] == name:
                return i
        raise ValueError('CONTROLLER_SCENE_MISSING:' + name)

    def _read(self, i):
        return read_payload(self.folder, self.rows[i][1])

    def _source_order(self):
        from luggage_mapping.observer import release_acknowledged
        from uld_occ_observer.srv import ReleaseSnapshot

        order = deque()
        pending = None
        previous = released = 0
        prefetch = self.launch['resolved'].get('operation_pipeline_mode') == 'prefetched'
        for i, (name, row) in enumerate(self.rows):
            if name.endswith(('_late_response', '_late_error.json')) or (
                    prefetch and name in ('request', 'response', 'suffix_prefetch.json')):
                continue
            start, end = row.get('monotonic_ns'), row.get('written_monotonic_ns')
            require(type(start) is type(end) is int and 0 < start <= end, 'CONTROLLER_SOURCE_ORDER')
            if name == 'observer_release_response':
                require(pending is not None and pending < start and release_acknowledged(
                    decode_cdr(self._read(i), ReleaseSnapshot.Response)), 'CONTROLLER_SOURCE_RELEASE')
                pending, released = None, end
                continue
            if name == 'observer_get_snapshot_request':
                require(pending is None and released < start, 'CONTROLLER_SOURCE_RELEASE')
            if name == 'observer_release_request':
                require(pending is None, 'CONTROLLER_SOURCE_RELEASE')
                pending = end
            if name == 'motion_dispatch.json':
                sent = json.loads(self._read(i))['monotonic_ns']
                require(type(sent) is int and previous < sent <= start, 'CONTROLLER_SOURCE_ORDER')
            require(previous < start, 'CONTROLLER_SOURCE_ORDER')
            previous = end
            order.append((name, i))
        require(pending is None, 'CONTROLLER_SOURCE_RELEASE')
        return order

    def _source_policy(self):
        from luggage_description.operation_timing import execution_observation_age_limit_ns
        from luggage_mapping.observer import DEFAULT_OBSERVER_MAX_AGE_MS
        from luggage_msgs.action import ExecuteJointOperationV2
        from luggage_msgs.srv import RetainSuctionObservationV2
        from luggage_perception.frozen_suction_service import binding_from_message
        from uld_occ_observer.srv import GetSnapshot

        goal = decode_cdr(self._read(0), ExecuteJointOperationV2.Goal)
        binding = binding_from_message(self.prepared.frozen_observation)
        require(goal.plan.plan_digest == self.plan.plan_digest and binding.request_id == goal.plan.request_id
                and binding.observation_id == binding.domain_sha256 == goal.plan.observation_id
                and binding.generation == goal.plan.generation and binding.box_id == goal.plan.box_id
                and binding.stamp_ns == goal.plan.observation_stamp_ns
                and binding.contact_model_hash == goal.plan.contact_model_hash
                and self.prepared.reason == 'OWNER_ISSUANCE_CURRENT'
                and self.prepared.policy_digest == self.launch['vertical_policy']['digest']
                and self.original.geometry_hash == goal.plan.geometry_hash
                and self.original.map_revision == goal.plan.map_revision, 'CONTROLLER_SOURCE_CONTEXT')
        scope_index, = (i for i, (name, _) in enumerate(self.rows) if name == 'stationary_map_scope.json')
        scope = json.loads(self._read(scope_index))
        static = self.launch['observer_inputs']['static_environment']
        stamp = self.original.last_integrated_stamp_ns or self.original.initialization_stamp_ns
        opened = scope['scope_open_stamp_ns']
        require(type(opened) is int and 0 < stamp <= opened and scope['static_environment'] is static
                and scope['original_acquisition_or_initialization_stamp_ns'] == stamp, 'CONTROLLER_SOURCE_SCOPE')
        age = DEFAULT_OBSERVER_MAX_AGE_MS if static else math.ceil((opened-stamp + math.ceil(goal.budget_s*1e9))/1e6)
        require(scope['max_retained_age_ms'] == age, 'CONTROLLER_SOURCE_SCOPE')
        contact_index, = (i for i, (name, _) in enumerate(self.rows) if name == 'stationary_contact_scope.json')
        contact = json.loads(self._read(contact_index))
        initial = contact['initial_admission_age_ns']
        budget = float(self.launch['resolved']['operation_prepare_budget_s'])
        require(contact['renews_acquisition'] is False and contact['original_acquisition_stamp_ns'] == binding.stamp_ns
                and contact['initial_admission_max_age_ns'] == execution_observation_age_limit_ns(budget)
                and type(initial) is int and initial >= 0 and contact['wall_deadline'] == scope['wall_deadline']
                and contact['max_retained_age_ns'] == initial + math.ceil(goal.budget_s*1e9), 'CONTROLLER_SOURCE_SCOPE')
        query = GetSnapshot.Request(expected_epoch=int(self.original.epoch), max_age_ms=age, allow_stale=static)
        prepared = CheckPreparedOperationV3.Request(plan=goal.plan, policy_digest=self.prepared.policy_digest)
        retained = RetainSuctionObservationV2.Request(request_id=binding.request_id, observation_id=binding.observation_id,
            generation=binding.generation, domain_sha256=binding.domain_sha256, detection=goal.detection,
            expected_binding=self.prepared.frozen_observation)
        return query, prepared, retained

    def _lost_page(self, page, lease):
        from luggage_mapping.observer import expired_handle
        from uld_occ_observer.srv import (ReadCargoGeometry, ReadSurface, ReadCells,
                                          ReadMeasuredTop, ReadElevationStatsV1)

        services = {'read_cargo_geometry': ReadCargoGeometry, 'observer_read_surface': ReadSurface,
                    'observer_read_cells': ReadCells, 'observer_read_measured_top': ReadMeasuredTop,
                    'observer_read_elevation_stats_v1': ReadElevationStatsV1}
        (sent, i), (received, j) = page
        kind = sent.removesuffix('_request')
        require(kind in services and received == kind+'_response', 'CONTROLLER_SOURCE_RETRY')
        service = services[kind]
        require(decode_cdr(self._read(i), service.Request).handle == lease.handle and expired_handle(
            decode_cdr(self._read(j), service.Response), lease.identity, lease.generation), 'CONTROLLER_SOURCE_RETRY')

    def _world_key(self, scene):
        from copy import copy

        self.static.admit(scene)
        objects = list(scene.world.collision_objects)
        index = next(i for i, obj in enumerate(objects) if obj.id == self.static.container_id)
        mesh, = objects[index].meshes
        objects[index] = copy(objects[index])
        objects[index].meshes = []
        rest = copy(scene)
        rest.world = copy(scene.world)
        rest.world.collision_objects = objects
        return index, serialize_message(mesh), proposal_scene_hash(rest)

    def _source_payload(self, scene, phase, geometry):
        from luggage_planning.joint_operation.scenes import _box, same_payload_object, SUCTION_TOUCH_LINKS

        error = 'CONTROLLER_SOURCE_PAYLOAD'
        placed = 'joint-operation-placed:' + self.plan.plan_digest
        objects = [o for o in scene.world.collision_objects if o.id in (self.pickup, placed)]
        attached = scene.robot_state.attached_collision_objects
        require(not scene.is_diff or len(objects) == len(scene.world.collision_objects), error)
        if phase == 'settled':
            require(not attached and len(objects) == 1 and objects[0].operation == objects[0].ADD
                    and same_payload_object(objects[0], geometry), error)
            return
        envelope = geometry.conservative
        if phase in ('seal', 'carry'):
            frame = 'suction_contact_frame'
            if phase == 'seal':
                joints = scene.robot_state.joint_state
                require(len(set(joints.name)) == len(joints.name) == len(joints.position), error)
                q = [joints.position[joints.name.index(k)] for k in JOINTS]
                pose = Transform.from_matrix(self.model.urdf.tcp(q, self.model.path)).inverse()
            else:
                pose = Transform(envelope.t_tcp_box_translation, envelope.t_tcp_box_quaternion_xyzw)
            expected = _box(self.pickup, envelope.dimensions_wdh, pose, frame)
            require(not objects and len(attached) == 1 and attached[0].link_name == frame
                    and sorted(attached[0].touch_links) == sorted(SUCTION_TOUCH_LINKS)
                    and attached[0].object.operation == expected.ADD
                    and same_payload_object(attached[0].object, expected), error)
            return
        require(not attached, error)
        if phase == 'origin':
            if objects:
                from luggage_msgs.action import ExecuteJointOperationV2
                from luggage_perception.ros_suction_domain import domain_from_message
                from luggage_planning.joint_operation.candidates import admit_pickup_association
                from types import SimpleNamespace

                domain = domain_from_message(decode_cdr(self._read(0), ExecuteJointOperationV2.Goal).top_domain)
                require(len(objects) == 1 and objects[0].id == self.pickup, error)
                admit_pickup_association(SimpleNamespace(scene_cdr=serialize_message(scene)), domain, self.pickup)
            return
        if phase == 'released':
            require(not objects, error)
            return
        if phase == 'placed' and scene.is_diff:
            require(len(objects) == 2 and objects[0].id == self.pickup and objects[0].operation == objects[0].REMOVE,
                    error)
            objects.pop(0)
        nominal = (self.plan.world_from_pick_box if phase == 'pick' else
                   settled_box_from_release(self.model, self.plan, geometry, self.container, self.gap))
        pose = Transform(*geometry.conservative_pose_at_box(nominal.translation, nominal.quaternion_xyzw))
        expected = _box(placed if phase == 'placed' else self.pickup, envelope.dimensions_wdh, pose, 'world')
        require(len(objects) == 1 and objects[0].operation == expected.ADD
                and same_payload_object(objects[0], expected), error)

    def _source_context(self, order, prepared, retained):
        from luggage_description.payload_geometry.transport import geometry_from_message
        from luggage_msgs.srv import RetainSuctionObservationV2, VacuumCommandV2
        from luggage_planning.joint_operation.vertical_selection import VerticalSelection
        from moveit_msgs.srv import ApplyPlanningScene

        rows = deque(order)
        error = 'CONTROLLER_SOURCE_CONTEXT'

        def take(name, schema=None):
            require(rows and rows[0][0] == name, error)
            _, i = rows.popleft()
            if schema:
                return decode_cdr(self._read(i), schema)
            return i

        def owner():
            require(take('check_prepared_request', CheckPreparedOperationV3.Request) == prepared
                    and take('check_prepared_response', CheckPreparedOperationV3.Response) == self.prepared, error)

        def retain():
            require(take('retain_request', RetainSuctionObservationV2.Request) == retained, error)
            reply = take('retain_response', RetainSuctionObservationV2.Response)
            require(reply.retained and reply.reason == 'MEASURED_OBSERVATION_RETAINED'
                    and reply.binding == retained.expected_binding, error)

        def scene():
            require(rows and rows[0][0] == 'current_scene_request', error)
            scenes[rows[0][1]] = phase, geometry
            take('current_scene_request')
            take('current_scene_response')

        def publish(service, target):
            nonlocal phase, geometry
            diff = take(service+'_request', ApplyPlanningScene.Request).scene
            require(diff.is_diff and diff.robot_state.is_diff
                    and take(service+'_response', ApplyPlanningScene.Response).success, error)
            if target == 'settled':
                geometry, = diff.world.collision_objects
                require(geometry.id == 'joint-operation-placed:' + self.plan.plan_digest, error)
            phase = target
            self._source_payload(diff, phase, geometry)

        take('execute_goal')
        take('stage.json')
        owner()
        require(json.loads(self._read(take('vertical_selection.json'))) ==
                asdict(VerticalSelection.from_response(self.prepared)), error)
        take('stationary_map_scope.json')
        retain()
        take('stationary_contact_scope.json')
        retain()
        require(rows and rows[0][0] == 'observer_get_snapshot_request', error)
        leg = 0
        phase, geometry = 'origin', self.plan.predicted_attachment
        scenes = {}
        checks = []
        while rows:
            name, i = rows[0]
            expected = self.plan.legs[leg].phase if leg < 6 else 'placed'
            if name == 'check_prepared_request':
                owner()
                double = bool(rows) and rows[0][0] == 'check_prepared_request'
                if double:
                    owner()
                retain()
                require(phase == expected and len(rows) > 2 and rows[2][0] == 'observer_release_request', error)
                if leg == 6:
                    require(not double, error)
                else:
                    require(len(checks) < 2, error)
                    checks.append(2 if double else 1)
                take('observer_get_snapshot_request')
                continue
            if name == 'confirm_attachment_request':
                require(leg == 2 and phase == 'pick', error)
                command = take(name, VacuumCommandV2.Request)
                reply = take('confirm_attachment_response', VacuumCommandV2.Response)
                owner()
                require(command.enable and command == take('stationary_vacuum_request', VacuumCommandV2.Request)
                        and reply.success and reply.has_measured_attachment
                        and reply == take('stationary_vacuum_response', VacuumCommandV2.Response), error)
                take('stationary_vacuum_request_fields.json')
                take('stationary_vacuum_response_fields.json')
                retain()
                take('actual_contact_request')
                take('actual_contact_response')
                owner()
                take('stationary_attachment_evidence')
                owner()
                phase, geometry = 'seal', geometry_from_message(reply.conservative_geometry)
                scene()
                publish('owned_payload_scene', 'carry')
                continue
            if name == 'confirm_release_request':
                require(leg == 5 and phase == 'carry' and not take(name, VacuumCommandV2.Request).enable
                        and take('confirm_release_response', VacuumCommandV2.Response).success, error)
                phase = 'released'
                continue
            if name == 'current_scene_request':
                scene()
                if phase == 'released':
                    publish('owned_payload_scene', 'retreat')
                    scene()
                else:
                    require(leg == 6 and phase in ('retreat', 'placed'), error)
                    phase = 'finalizing' if phase == 'retreat' else 'qualifying'
                continue
            if name in ('finalize_owned_world_request', 'publish_settled_world_request'):
                if name == 'finalize_owned_world_request':
                    require(phase == 'finalizing', error)
                    publish('finalize_owned_world', 'placed')
                else:
                    require(phase == 'qualifying', error)
                    publish('publish_settled_world', 'settled')
                scene()
                continue
            rows.popleft()
            if name == 'observer_get_snapshot_request':
                require(len(rows) > 1 and rows[1][0] == 'read_cargo_geometry_request'
                        and phase in ('origin', 'settled', expected), error)
            elif name == 'observer_release_request' and rows and rows[0][0] != 'observer_get_snapshot_request':
                scene()
            elif name == 'execution_capture_timing.json':
                require(checks in ([], [1]), error)
                checks.clear()
                if phase == 'origin':
                    scene()
                    publish('owned_payload_scene', 'pick')
            elif name == 'native_suffix_verdict.json':
                verdict = json.loads(self._read(i))
                count = 1 if verdict['reason'] == 'CERTIFICATE_OR_SOURCE_NOT_CURRENT' else 2
                require(checks == [2]*count and verdict['index'] == leg, error)
                checks.clear()
            elif name == 'strict_motion_outcome.json':
                outcome = json.loads(self._read(i))
                require(outcome['index'] == leg < 6 and phase == expected and checks in ([], [1]), error)
                checks.clear()
                if outcome['success'] is True:
                    leg += 1
            else:
                require(not name.startswith(('check_prepared_', 'retain_', 'confirm_attachment_', 'confirm_release_',
                        'owned_payload_scene_', 'finalize_owned_world_', 'publish_settled_world_', 'current_scene_',
                        'stationary_vacuum_', 'stationary_attachment_evidence', 'stationary_contact_scope.')), error)
        require(leg == 6 and phase in ('placed', 'settled', 'qualifying') and not checks, error)
        return scenes

    def validate_sources(self):
        from luggage_mapping.observer import (LeaseIdentity, admit_response, declaration_only, lease_age_admitted,
                                              matches_configuration)
        from moveit_msgs.msg import PlanningSceneComponents as C
        from uld_occ_observer.srv import GetSnapshot, ReleaseSnapshot, ReadCargoGeometry

        query, prepared, retained = self._source_policy()
        components = (C.SCENE_SETTINGS | C.ROBOT_STATE | C.ROBOT_STATE_ATTACHED_OBJECTS | C.WORLD_OBJECT_NAMES
                      | C.WORLD_OBJECT_GEOMETRY | C.OCTOMAP | C.TRANSFORMS | C.ALLOWED_COLLISION_MATRIX
                      | C.LINK_PADDING_AND_SCALING)
        order = self._source_order()
        contexts = self._source_context(order, prepared, retained)
        previous, query_time = self.original, 0
        handles = set()
        checked = None
        last_world = None
        retry = False

        def take(name, schema=None):
            require(order and order[0][0] == name, 'CONTROLLER_SOURCE_MISSING:' + name)
            raw = self._read(order.popleft()[1])
            return decode_cdr(raw, schema) if schema else json.loads(raw)

        def current_scene():
            require(order and order[0][1] in contexts, 'CONTROLLER_SOURCE_WORLD_QUERY')
            context = contexts[order[0][1]]
            require(take('current_scene_request', GetPlanningScene.Request).components.components == components,
                    'CONTROLLER_SOURCE_WORLD_QUERY')
            scene = take('current_scene_response', GetPlanningScene.Response).scene
            self._source_payload(scene, *context)
            return scene

        while order:
            name = order[0][0]
            if name == 'current_scene_request':
                self.static.admit(current_scene())
                continue
            if name != 'observer_get_snapshot_request':
                require(name not in ('observer_get_snapshot_response', 'observer_release_request',
                                     'current_scene_response', 'current_source_verdict.json',
                                     'execution_capture_timing.json'),
                        'CONTROLLER_SOURCE_ORPHAN')
                order.popleft()
                continue
            require(take(name, GetSnapshot.Request) == query, 'CONTROLLER_SOURCE_QUERY')
            lease = take('observer_get_snapshot_response', GetSnapshot.Response)
            info = LeaseIdentity.from_response(lease)
            admit_response(lease, info.identity, self.original.validity_generation)
            require(lease.handle and lease.handle not in handles and matches_configuration(lease.identity, self.config)
                    and lease_age_admitted(lease, query.max_age_ms, static_environment=query.allow_stale)
                    and lease.stale == (lease.age_ns > query.max_age_ms*10**6 and not declaration_only(info.identity)),
                    'CONTROLLER_SOURCE_LEASE')
            handles.add(lease.handle)
            current = OperationMapSource(scene_revision=self.original.scene_revision, content_sha256='0'*64,
                validity_generation=info.generation, **info.identity)
            require(source_lifecycle_progress(previous, current) and info.query_time_ns >= query_time,
                    'CONTROLLER_SOURCE_BACKWARDS')
            previous, query_time = current, info.query_time_ns
            capture = order and order[0][0] == 'read_cargo_geometry_request'
            require(not retry or capture, 'CONTROLLER_SOURCE_RETRY')
            if capture:
                pages = []
                while order and order[0][0].startswith(('read_cargo_geometry_', 'observer_read_')):
                    pages.append(order.popleft())
                require(len(pages) >= 2 and pages[1][0] == 'read_cargo_geometry_response'
                        and decode_cdr(self._read(pages[0][1]), ReadCargoGeometry.Request).handle == lease.handle,
                        'CONTROLLER_SOURCE_CARGO')
            require(take('observer_release_request', ReleaseSnapshot.Request).handle == lease.handle,
                    'CONTROLLER_SOURCE_RELEASE')
            if capture and order and order[0][0] == 'observer_get_snapshot_request':
                require(not retry, 'CONTROLLER_SOURCE_RETRY')
                self._lost_page(pages[-2:], info)
                retry = True
                continue
            retry = False
            if capture:
                admit_response(decode_cdr(self._read(pages[1][1]), ReadCargoGeometry.Response),
                               info.identity, info.generation)
            scene = current_scene()
            key = self._world_key(scene)
            if key != last_world:
                world = proposal_scene_hash(scene)
                last_world = key
            if capture:
                timing = take('execution_capture_timing.json')
                require(type(timing['map_revision']) is int and timing['map_revision'] == current.map_revision,
                        'CONTROLLER_SOURCE_CAPTURE')
                checked, baseline = current, world
            else:
                require(checked, 'CONTROLLER_SOURCE_CONTEXT')
                verdict = take('current_source_verdict.json')
                require(verdict['policy'] == 'lifecycle_and_world' and verdict['source_admitted'] is True
                        and type(verdict['checked_revision']) is type(verdict['current_revision']) is int
                        and verdict['checked_revision'] == checked.map_revision
                        and verdict['current_revision'] == current.map_revision
                        and verdict['world_equal'] is (world == baseline), 'CONTROLLER_SOURCE_VERDICT')

    def _load_capture(self, t, source, *, retreat=False, refresh=False):
        require(t > 1 and self.rows[t-2][0] == 'current_scene_request'
                and self.rows[t-1][0] == 'current_scene_response', 'CONTROLLER_SCENE_ORDER')
        key = t, source, refresh, retreat
        if self._view_window and key in self._view_cache:
            return self._view_cache[key]
        measured = execution_snapshot(self.folder, self.rows[:t+1], self.config, self.launch,
                                      self.plan.identity.request_id, source, refresh=refresh)
        baseline = self.static.admit(decode_cdr(self._read(t-1), GetPlanningScene.Response).scene)
        alias = ('joint-operation-placed:' + self.plan.plan_digest, self.pickup) if retreat else None
        snapshot = build_private_snapshot(measured.surface, baseline, self.model.model_sha256, self.container,
                                          volume=measured.volume, active_cargo_alias=alias,
                                          **self.launch['collision_policy'])
        provenance = OperationMapRefresh(self.original, measured.source,
                                         sha256(measured.surface.record_json).hexdigest())
        require(provenance.admits(self.plan.identity, snapshot), 'CONTROLLER_SCENE_SOURCE')
        if self._view_window:
            self._view_cache[key] = snapshot, measured
        return snapshot, measured

    def _capture(self, end, source, *, retreat=False, refresh=False):
        if not refresh:
            t = self._prior('execution_capture_timing.json', end)
            return self._load_capture(t, source, retreat=retreat)[0]
        acquisition, acquired, reads = self._view_acquisition(end)
        require(source == acquired, 'CONTROLLER_VIEW_ACQUISITION')
        timings = [i for i in range(acquisition+1, end) if self.rows[i][0] == 'execution_capture_timing.json']
        markers = [i for i in range(acquisition+1, end) if self.rows[i][0] == 'explore_refresh_scene.cdr']
        require(reads + len(timings) <= 3, 'CONTROLLER_VIEW_READS')
        starts = [self._prior('observer_get_snapshot_request', t) for t in timings]
        boundaries = ('explore_motion_outcome.json', 'explore_postprocess.json', 'explore_proposal.json',
                      'explore_refresh_scene.cdr', 'explore_acquisitions.json', 'execution_capture_timing.json',
                      'explore_candidate_refused.json', 'explore_connection_request', 'explore_uld.json')
        for start, t in zip(starts, timings):
            require(start > acquisition and not any(name in boundaries for name, _ in self.rows[start:t]),
                    'CONTROLLER_VIEW_REFRESH_ORDER')
        leases = sum(name == 'read_cargo_geometry_request' for name, _ in self.rows[acquisition+1:end])
        require(timings and leases == len(markers) == len(timings), 'CONTROLLER_VIEW_REFRESH')
        for t, m, limit in zip(timings, markers, starts[1:]+[end]):
            require(t < m < limit and not any(name in boundaries for name, _ in self.rows[t+1:m]),
                    'CONTROLLER_VIEW_REFRESH_ORDER')
            marker = self.rows[m][1]
            begin, written = marker['monotonic_ns'], marker['written_monotonic_ns']
            require(type(begin) is type(written) is int
                    and self.rows[t][1]['written_monotonic_ns'] < begin <= written < self.rows[limit][1]['monotonic_ns'],
                    'CONTROLLER_VIEW_REFRESH_ORDER')
            snapshot, measured = self._load_capture(t, source, refresh=True)
            source = measured.source
            raw = self._read(m)
            require(decode_cdr(raw, PlanningScene, 'CONTROLLER_VIEW_REFRESH_CDR')
                    == deserialize_message(snapshot.scene_cdr, PlanningScene), 'CONTROLLER_VIEW_REFRESH_SCENE')
        return replace(snapshot, scene_cdr=raw, scene_content_hash=sha256(raw).hexdigest())

    def _carry_contact(self, sent, received, geometry, domain):
        from luggage_msgs.srv import CheckFrozenSuctionContactV2 as Contact
        from luggage_perception.directed_suction_quality import QUALITY_METRICS
        from luggage_perception.frozen_suction_observation import ActualFootprintResult
        from luggage_perception.frozen_suction_service import binding_from_message
        from luggage_planning.joint_operation.actual_contact import _matrix
        from luggage_planning.planning_contract.stationary_attachment import StationaryAttachmentEvidence

        seal, = (i for i, (name, _) in enumerate(self.rows) if name == 'stationary_attachment_evidence')
        evidence = StationaryAttachmentEvidence(**json.loads(self._read(seal)))
        frozen = self.prepared.frozen_observation
        binding = binding_from_message(frozen)
        identity = self.plan.identity
        require(seal < sent and evidence.request_id == binding.request_id == identity.request_id
                and evidence.box_id == binding.box_id == identity.box_id
                and evidence.generation == binding.generation == identity.generation
                and evidence.scene_revision == identity.scene_revision
                and evidence.box_acquisition_stamp_ns == binding.stamp_ns == identity.observation_stamp_ns
                and evidence.frozen_binding_sha256 == binding.digest()
                and binding.contact_model_hash == identity.contact_model_hash
                and binding.observation_id == identity.observation_id == binding.domain_sha256
                and evidence.geometry_sha256 == geometry.digest() and geometry.measured_dimensions_wdh == domain.box_wdh,
                'CONTROLLER_CONTACT_IDENTITY')
        relative = _matrix(Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw).inverse())
        query = decode_cdr(self._read(sent), Contact.Request)
        require(0 < query.budget_s <= 10. and query == Contact.Request(binding=frozen,
                attachment_geometry_sha256=geometry.digest(), measured_box_wdh=list(geometry.measured_dimensions_wdh),
                box_from_contact_frame=list(relative.ravel()), budget_s=query.budget_s), 'CONTROLLER_CONTACT_REQUEST')
        reply = decode_cdr(self._read(received), Contact.Response)
        original = decode_cdr(self._read(self._prior('actual_contact_response', seal)), Contact.Response)
        require(reply.checked and reply.accepted and reply.reason == 'FROZEN_ACTUAL_FOOTPRINT_QUALITY_OK'
                and reply.binding == frozen and reply.attachment_geometry_sha256 == geometry.digest()
                and reply == original, 'CONTROLLER_CONTACT_RESPONSE')
        metrics = json.loads(reply.quality_metrics_json)
        pose = tuple(reply.world_from_contact_frame_at_observation)
        expected = _matrix(Transform(domain.box_xyz_world, domain.box_quaternion_xyzw)) @ relative
        require(isinstance(metrics, dict) and set(metrics) == set(QUALITY_METRICS)
                and all(type(v) in (int, float) and math.isfinite(v) for v in metrics.values())
                and np.allclose(pose, expected.ravel(), atol=1e-9, rtol=0), 'CONTROLLER_CONTACT_QUALITY')
        result = ActualFootprintResult(binding.digest(), geometry.digest(), geometry.measured_dimensions_wdh,
            tuple(relative.ravel()), reply.accepted, reply.reason, pose, tuple((k, metrics[k]) for k in QUALITY_METRICS),
            reply.plane_height_offset_m, reply.normal_difference_rad)
        require(result.digest() == reply.evidence_sha256 == evidence.actual_footprint_sha256,
                'CONTROLLER_CONTACT_EVIDENCE')

    def _placement(self, measured, geometry, domain):
        from luggage_description.operation_ratios import replay_ratios
        from luggage_packing.continuous_support import CONTINUOUS, prepared_elevation, support_settings
        from luggage_planning.joint_operation.placement_admission import domain_support
        from luggage_planning.placement_prior.requests import admit_placement_targets

        policy = self.launch['support_policy']
        require(policy['policy'] == CONTINUOUS, 'TOP_SUPPORT_POLICY')
        params = domain_support(domain, support_settings(CONTINUOUS, policy['thresholds']),
                                replay_ratios(self.launch).min_support_ratio)
        params['max_combined_release_drop_m'] = self.launch['vertical_policy']['vertical']['max_combined_release_drop_m']
        pinned = prepared_elevation(self.plan.candidate_id, params)
        require(measured.source != self.original or measured.volume.elevation_evidence_digest == pinned,
                'ELEVATION_LEASE_MISMATCH')
        collision = self.launch['collision_policy']
        margin = collision['collision_margin_m']
        target = self.container.inverse().compose(self.plan.world_from_settled_box)
        verdicts = []
        accepted, = admit_placement_targets(measured.surface, geometry.measured_dimensions_wdh, (target,),
            volume=measured.volume, geometry=geometry, release_gap_m=self.gap, support_params=params,
            obstacle_margin_xyz=(margin, margin, collision['vertical_collision_margin_m']), on_verdict=verdicts.append)
        require(accepted and len(verdicts) == 1, 'CONTROLLER_PLACEMENT_REFUSED')
        return verdicts[0]

    def _admission(self, t, i, index, admission, measured, geometry, target):
        from luggage_msgs.action import ExecuteJointOperationV2
        from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection

        carry = self.plan.legs[index].phase == 'carry'
        source, placement = 'current_source_verdict.json', 'settled_box_admission.json'
        contacts = ('actual_contact_request', 'actual_contact_response') if carry else ()
        events = [(name, j) for j, (name, _) in enumerate(self.rows[t+1:i], t+1)
                  if name in (source, placement) or name.startswith('actual_contact_')]
        require(tuple(name for name, _ in events) == (source, *contacts, placement, source),
                'CONTROLLER_ADMISSION_ORDER')
        if index == 5:
            verdict = dict(accepted=True, reason=None, policy='canonical_released_geometry', nominal_target_matches=True,
                           requested_slot=asdict(self.plan.world_from_settled_box), bound_released_target=asdict(target),
                           compared_released_target=asdict(target))
        else:
            goal = decode_cdr(self._read(0), ExecuteJointOperationV2.Goal)
            domain = domain_from_message(goal.top_domain)
            identity = self.plan.identity
            require(domain.digest() == identity.observation_id, 'CONTROLLER_ADMISSION_DOMAIN')
            require_matching_detection(domain, goal.detection, generation=identity.generation,
                                       contact_model_hash=identity.contact_model_hash)
            if carry:
                self._carry_contact(events[1][1], events[2][1], geometry, domain)
            verdict = self._placement(measured, geometry, domain)
        expected = dict(schema='settled_box_admission_v1', map_source=asdict(measured.source),
                        geometry_digest=geometry.digest(), verdict=verdict)
        require(json.dumps(admission, sort_keys=True, allow_nan=False)
                == json.dumps(expected, sort_keys=True, allow_nan=False),
                'TOP_LEG4_PREDICTION' if index == 4 else 'CONTROLLER_PLACEMENT_ADMISSION')

    def suffix(self, verdict, timestamp, request, first, geometry, reused):
        i, = (j for j, (name, row) in enumerate(self.rows)
              if name == 'native_suffix_verdict.json' and row['monotonic_ns'] == timestamp)
        s = self._prior('settled_box_admission.json', i)
        t = self._prior('execution_capture_timing.json', i)
        require(self.previous_capture < t < s
                and (reused or self.rows[s][1]['monotonic_ns'] <= first['monotonic_ns']),
                'CONTROLLER_SCENE_CAPTURE')
        self.previous_capture = t
        admission = json.loads(self._read(s))
        source = OperationMapSource(**admission['map_source'])
        require(source.map_revision == verdict['map_revision'] and admission['geometry_digest'] == geometry.digest(),
                'CONTROLLER_SCENE_BINDING')
        snapshot, measured = self._load_capture(t, source, retreat=verdict['index'] == 5)
        target = settled_box_from_release(self.model, self.plan, geometry, self.container, self.gap)
        self._admission(t, i, verdict['index'], admission, measured, geometry, target)
        scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
        scene.robot_state.attached_collision_objects = [
            obj for obj in scene.robot_state.attached_collision_objects if obj.object.id != self.pickup]
        phases = build_operation_scenes(replace(snapshot, scene_cdr=serialize_message(scene)),
                                        pickup_object_id=self.pickup, geometry=geometry,
                                        world_from_pick_box=self.plan.world_from_pick_box,
                                        world_from_settled_box=target)
        expected = [deserialize_message(phases.for_phase(p).scene_cdr, PlanningScene) for p in PHASES]
        if reused:
            from copy import copy
            actual = copy(request)
            actual.load_state_scenes = expected
            require(geometric_request_key(actual, self.model.model_sha256)
                    == geometric_request_key(request, self.model.model_sha256), 'CONTROLLER_REUSED_SCENE')
        else:
            require(request.load_state_scenes == expected, 'CONTROLLER_COLLISION_SCENE')

    def _connection(self, current, p, c, end, request):
        r = self._prior('explore_connection_response', end)
        proposal = json.loads(self._read(p))
        name = self.plan.identity.request_id + ':explore:' + proposal['view']
        connection = decode_cdr(self._read(c), PlanSnapshotJointPathV2.Request)
        reply = decode_cdr(self._read(r), PlanSnapshotJointPathV2.Response)
        path = request.legs[0].knots
        require(p < c < r and request.request_id == connection.request_id
                and request.request_id in (name, name+':corridor')
                and connection.model_sha256 == self.model.model_sha256
                and len(path.points) >= 2
                and list(connection.start_joints) == list(path.points[0].positions)
                and list(connection.goal_joints) == list(path.points[-1].positions), 'CONTROLLER_VIEW_PATH')
        proposed = proposal_snapshot(current, self.static.container_id)
        digest = sha256(connection.scene_cdr).hexdigest()
        require((request.request_id != name or digest == proposal['proposal_scene_sha256'])
                and digest == connection.scene_sha256
                and decode_cdr(bytes(connection.scene_cdr), PlanningScene)
                == deserialize_message(proposed.scene_cdr, PlanningScene), 'CONTROLLER_VIEW_PROPOSAL')
        identity = (*proposed.identity[:-1], digest)
        checked = validate_connection_response(reply, request_id=request.request_id,
            snapshot_id=sha256(repr(identity).encode()).hexdigest(), model_sha256=self.model.model_sha256,
            scene_sha256=digest, start=connection.start_joints, goal=connection.goal_joints)
        require(checked.success and reply.snapshot_id == connection.snapshot_id, 'CONTROLLER_VIEW_CONNECTION')
        return proposal['pinned_scene_sha256']

    def _view_acquisition(self, end):
        acquisition = self._prior('explore_acquisitions.json', end)
        receipt = json.loads(self._read(acquisition))
        require(receipt['captures'], 'CONTROLLER_VIEW_ACQUISITION')
        attempts = [capture['lease_attempts'] for capture in receipt['captures']]
        settled = self._prior('settle_sample.json', acquisition)
        leases = sum(name == 'read_cargo_geometry_request' for name, _ in self.rows[settled:acquisition])
        require(all(type(n) is int and 1 <= n <= 2 for n in attempts)
                and 1 <= leases <= sum(attempts) <= 3, 'CONTROLLER_VIEW_READS')
        source = OperationMapSource(**receipt['captures'][-1]['source'])
        require(source.last_integrated_stamp_ns >= receipt['settled_stamp_ns'] > receipt['release_stamp_ns'],
                'CONTROLLER_VIEW_ACQUISITION')
        return acquisition, source, sum(attempts)

    def _view_snapshot(self, proposal):
        acquisition, source, _ = self._view_acquisition(proposal)
        window = id(self.rows), acquisition
        if self._view_window != window:
            self._view_window, self._view_cache = window, {}
        snapshot = self._capture(acquisition, source)
        if self._prior('execution_capture_timing.json', proposal) > acquisition:
            snapshot = self._capture(proposal, source, refresh=True)
            require(json.loads(self._read(proposal))['pinned_scene_sha256'] == snapshot.scene_content_hash,
                    'CONTROLLER_VIEW_PIN')
        return snapshot, source

    def _proposal_scene(self, p, snapshot, pinned):
        name, marker = self.rows[p-1]
        require(name == 'explore_proposal_scene.cdr', 'CONTROLLER_VIEW_PROPOSAL_CAPTURE')
        start, end = marker['monotonic_ns'], marker['written_monotonic_ns']
        require(type(start) is type(end) is int
                and self.rows[p-2][1]['written_monotonic_ns'] < start <= end < self.rows[p][1]['monotonic_ns'],
                'CONTROLLER_VIEW_PROPOSAL_ORDER')
        raw = self._read(p-1)
        require(sha256(raw).hexdigest() == pinned and decode_cdr(raw, PlanningScene)
                == deserialize_message(snapshot.scene_cdr, PlanningScene), 'CONTROLLER_VIEW_PROPOSAL_CAPTURE')

    def view(self, row, request, limits):
        from luggage_newton.assets import APPROVED_PACKAGE
        from rosidl_runtime_py.convert import message_to_ordereddict

        i = int(row['file'][:5])
        p = self._prior('explore_proposal.json', i)
        u = self._prior('explore_uld.json', i)
        t = self._prior('execution_capture_timing.json', i)
        require(t < u, 'CONTROLLER_VIEW_PROOF_ORDER')
        velocity, acceleration = limits
        require(p < u and len(request.legs) == len(request.load_state_scenes) == 1
                and list(request.joint_velocity_limits) == [velocity]*6
                and list(request.joint_acceleration_limits) == [acceleration]*6, 'CONTROLLER_VIEW_SOURCE')
        path = request.legs[0].knots
        recorded = self.rows[u][1]
        start, end = recorded['monotonic_ns'], recorded['written_monotonic_ns']
        require(type(start) is type(end) is int
                and self.rows[p][1]['written_monotonic_ns'] < start <= end < row['monotonic_ns'],
                'CONTROLLER_VIEW_PROOF_ORDER')
        evidence = json.loads(self._read(u))
        proof = evidence['proof']
        elapsed = evidence.get('elapsed_s')
        expires = proof['expires']
        require(type(elapsed) in (int, float) and 0 < elapsed < VIEW_CLEARANCE_LIFETIME_S
                and type(expires) in (int, float)
                and row['monotonic_ns'] / 10**9 < expires <= start / 10**9 - elapsed + VIEW_CLEARANCE_LIFETIME_S,
                'CONTROLLER_VIEW_ULD')
        binding = proof['binding']
        trajectory = json.dumps(message_to_ordereddict(path), allow_nan=False, separators=(',', ':')).encode()
        frame = np.eye(4)
        frame[:3, :3] = Rotation.from_quat(self.container.quaternion_xyzw).as_matrix()
        frame[:3, 3] = self.container.translation
        require(evidence['passed'] is True and binding['trajectory_sha256'] == sha256(trajectory).hexdigest()
                and binding['transform_sha256'] == sha256(frame.tobytes()).hexdigest()
                and re.fullmatch('[0-9a-f]{64}', binding['scene_sha256'])
                and proof['links'] == [*TOOL_COLLISION_LINKS, *(f'elfin_link{j}' for j in range(1, len(JOINTS)+1))]
                and binding['asset_sha256'] == APPROVED_PACKAGE and binding['model_sha256'] == self.model.model_sha256
                and binding['revision'] == request.scene_revision == self.plan.identity.scene_revision
                and proof['knots'] == len(path.points) == proof['intervals'] + 1
                and binding['clearance_m'] == CLEARANCE_M < proof['lower_bound_m'] < math.inf,
                'CONTROLLER_VIEW_ULD')
        original, source = self._view_snapshot(p)
        c = self._prior('explore_connection_request', u)
        snapshot = original
        if self._prior('execution_capture_timing.json', c) > p:
            snapshot = self._capture(c, source, refresh=True)
        pinned = self._connection(snapshot, p, c, u, request)
        bounded = bounded_recording(self.folder)
        if not bounded:
            self._proposal_scene(p, original, pinned)
        if t > c:
            snapshot = self._capture(u, source, refresh=True)
        if t > p:
            pinned = snapshot.scene_content_hash
        require(pinned == binding['scene_sha256'] and pinned != '0'*64, 'CONTROLLER_VIEW_PIN')
        require(request.load_state_scenes[0] == deserialize_message(snapshot.scene_cdr, PlanningScene),
                'CONTROLLER_VIEW_SCENE')
        if not bounded or t > self._prior('explore_acquisitions.json', p):
            require(request.scene_digest == pinned, 'CONTROLLER_VIEW_SCENE_DIGEST')
        return expires
