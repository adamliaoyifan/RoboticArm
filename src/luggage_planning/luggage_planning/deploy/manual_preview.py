"""Live, read-only H2 adapter. No controller, action client or map-write endpoint."""
from collections import deque
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic
from uuid import uuid4

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.runtime_identity import scene_revision_from_path
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
from luggage_mapping.source import map_source_from_message, same_planning_source_identity
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import CheckPreparedOperationV2, DetectLuggage, PrepareJointOperationV2
from luggage_perception.frozen_suction_service import binding_from_message
from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, OperationIdentity
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from uld_occ_observer.msg import UpdateReceipt
from uld_occ_observer.srv import GetValidity

from .manual_handoff import ManualScan, encode, source_receipt, stationary


PREFIX = '/uld_occ_observer'


def timestamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def owner_id(node):
    endpoints = node.get_publishers_info_by_topic(PREFIX + '/receipts')
    if len(endpoints) != 1:
        raise ValueError('UNIQUE_OBSERVER_PUBLISHER_REQUIRED')
    publisher = endpoints[0]
    nodes = node.get_node_names_and_namespaces()
    expected = ('uld_occ_observer', PREFIX)
    if ((publisher.node_name, publisher.node_namespace) != expected or nodes.count(expected) != 1
            or not any(publisher.endpoint_gid)):
        raise ValueError('UNIQUE_OBSERVER_OWNER_REQUIRED')
    for pair in nodes:
        services = dict(node.get_service_names_and_types_by_node(*pair))
        for name in ('get_validity', 'get_snapshot', 'read_cells', 'read_surface', 'read_cargo_geometry', 'release_snapshot'):
            if (PREFIX + '/' + name in services) != (pair == expected):
                raise ValueError('AMBIGUOUS_OBSERVER_SERVICE:' + name)
    return bytes(publisher.endpoint_gid).hex()


def validate_plan(req, prepared, checked, captured):
    if not prepared.success or not checked.current:
        raise ValueError('PREVIEW_NO_LONGER_ISSUED')
    source = map_source_from_message(checked.map_source)
    frozen = binding_from_message(checked.frozen_observation)
    msg = prepared.plan
    if (not same_planning_source_identity(captured.source, source)
            or not source.observed_revision or not source.last_integrated_stamp_ns
            or (frozen.request_id, frozen.box_id, frozen.observation_id, frozen.generation, frozen.stamp_ns) !=
               (req.request_id, req.detection.id, req.observation_id, req.generation, timestamp(req.detection))
            or not frozen.retention_id or tuple(req.start_joints) != tuple(msg.start_joints)):
        raise ValueError('PREVIEW_ISSUANCE_MISMATCH')
    identity = OperationIdentity(req.request_id, source.scene_revision, msg.snapshot_id, req.geometry_hash,
        req.expected_model_sha256, req.expected_map_revision, req.observation_id, frozen.stamp_ns,
        req.robot_state_stamp_ns, req.detection.id, req.generation, frozen.contact_model_hash)
    return operation_plan_from_message(msg, identity, msg.plan_digest)


class PreviewPorts:
    def __init__(self, node, executor, args):
        self.node, self.executor, self.args = node, executor, args
        self.clients = {}
        self.launch = launch = json.loads((args.run_dir/'launch.json').read_bytes())
        owner = launch['map_owner']
        if (launch['entry'] != 'hardware_packing' or owner['backend'] != 'observer'
                or launch['startup_authorizes_motion'] is not False or launch['search_mode'] != 'canonical'):
            raise ValueError('PLAN_ONLY_CANONICAL_HARDWARE_ENTRY_REQUIRED')
        self.config = ObserverConfiguration.load(owner['geometry_file'], owner['config_file'])
        self.port = ObserverSnapshotPort(node, configuration=self.config, call=self.call,
            max_age_ms=args.max_age_ms, canonical_geometry=True, static_environment=False)
        self.joints, self.receipts, self.domains = deque(maxlen=4096), deque(maxlen=1024), deque(maxlen=8)
        node.create_subscription(JointState, '/joint_states', self.joints.append, 100)
        node.create_subscription(UpdateReceipt, PREFIX + '/receipts', self.receipts.append, 1024)
        node.create_subscription(SuctionTopDomainV2, '/luggage/suction_top_domain_v2',
                                 self.domains.append, qos_profile_sensor_data)

    def now(self):
        return self.node.get_clock().now().nanoseconds

    def rpc(self, name, service, request, deadline):
        if name not in self.clients:
            self.clients[name] = self.node.create_client(service, name)
        return self.call(self.clients[name], request, deadline)

    def call(self, client, request, deadline, boundary=None, *, late_response=None):
        if not client.wait_for_service(timeout_sec=max(0., deadline-monotonic())):
            raise TimeoutError('MISSING_READ_ONLY_SERVICE:' + client.srv_name)
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=max(0., deadline-monotonic()))
        if not future.done():
            if late_response:
                future.add_done_callback(lambda f: late_response(f.result()))
            else:
                client.remove_pending_request(future)
            raise TimeoutError('HANDOFF_DEADLINE:' + client.srv_name)
        return future.result()

    def parameters(self, name, keys, deadline):
        result = self.rpc(name+'/get_parameters', GetParameters, GetParameters.Request(names=keys), deadline)
        return [parameter_value_to_python(p) for p in result.values]

    def identity(self, deadline):
        from rclpy.action.graph import get_action_server_names_and_types_by_node
        graph = self.node.get_node_names_and_namespaces()
        if (self.parameters('/move_group', ['allow_trajectory_execution'], deadline) != [False]
                or self.parameters('/vacuum_controller', ['backend'], deadline) != ['stub']
                or any(name == 'trajectory_executor' for name, _ in graph)
                or any('control_msgs/action/FollowJointTrajectory' in types for pair in graph
                       for _, types in get_action_server_names_and_types_by_node(self.node, *pair))):
            raise ValueError('PLAN_ONLY_GRAPH_REQUIRED')
        launch = self.launch
        xml, semantic, scene, revision, mode, backend, simulated = self.parameters('/joint_operation_prepare',
            ['robot_description','robot_description_semantic','scene_tf_config','frame_scene_revision',
             'search_mode','map_backend','use_sim_time'], deadline)
        calibration = sha256(xml.encode()).hexdigest()
        if (calibration != self.args.calibration_sha256 or sha256((xml+semantic).encode()).hexdigest() != launch['model_sha256']
                or sha256(Path(scene).read_bytes()).hexdigest() != self.args.scene_sha256
                or revision != launch['scene_revision'] or scene_revision_from_path(scene) != revision
                or (mode, backend, simulated) != ('canonical', 'observer', False)
                or descriptor_from_scene_config(load_scene_tf_config(scene)).geometry_hash != self.config.descriptor()['geometry_hash']):
            raise ValueError('LIVE_CALIBRATION_OR_SCENE_MISMATCH')
        validity = self.rpc(PREFIX+'/get_validity', GetValidity, GetValidity.Request(), deadline)
        if not validity.epoch:
            raise ValueError('OBSERVER_EPOCH_UNAVAILABLE')
        return owner_id(self.node), calibration, validity

    def open(self, deadline):
        owner, calibration, valid = self.identity(deadline)
        return ManualScan(uuid4().hex, owner, self.args.operator_id, str(valid.epoch), self.launch['scene_revision'],
            self.config.descriptor()['geometry_hash'], self.config.config_digest, calibration, self.now(),
            baseline_observed_revision=valid.observed_revision)

    def capture(self, scan, request, deadline):
        return self.port.capture(scene_revision=scan.scene_revision, request_id=request, expected_epoch=scan.epoch,
                                 expected_revision=None, deadline=deadline)

    def measured_joints(self):
        end = timestamp(self.joints[-1]) if self.joints else 0
        window_ns = self.args.stationary_window_ms * 10**6
        samples = []
        for msg in reversed(self.joints):
            if len(set(msg.name)) != len(msg.name) or len(msg.name) != len(msg.position):
                raise ValueError('INVALID_JOINT_SAMPLE')
            positions = dict(zip(msg.name, msg.position))
            samples.append((timestamp(msg), tuple(positions[name] for name in OPERATION_JOINTS)))
            if end-timestamp(msg) >= window_ns:
                break
        samples.reverse()
        sample = stationary(samples, now_ns=self.now(), window_ns=window_ns,
            age_ns=self.args.max_age_ms*10**6, tolerance_rad=self.args.stationary_tolerance_rad)
        return sample, samples

    def integrated_receipt(self, scan, captured):
        source = captured.source
        for row in reversed(self.receipts):
            identity = row.identity
            if (row.status == 'INTEGRATED' and row.accepted_points > 0 and row.free_keys + row.hit_keys > 0
                    and row.sensor_id and row.observation_id and str(identity.epoch) == scan.epoch
                    and identity.geometry_hash == scan.geometry_hash and identity.config_digest == scan.config_digest
                    and scan.opened_ns < row.input_stamp_ns <= source.last_integrated_stamp_ns
                    and scan.baseline_observed_revision < identity.observed_revision <= source.observed_revision):
                return row
        raise ValueError('NO_SENSOR_INTEGRATION_THIS_SCAN')

    def scene(self, deadline):
        fields = PlanningSceneComponents
        req = GetPlanningScene.Request()
        req.components.components = (fields.SCENE_SETTINGS | fields.ROBOT_STATE | fields.ROBOT_STATE_ATTACHED_OBJECTS
            | fields.WORLD_OBJECT_NAMES | fields.WORLD_OBJECT_GEOMETRY | fields.OCTOMAP | fields.TRANSFORMS
            | fields.ALLOWED_COLLISION_MATRIX | fields.LINK_PADDING_AND_SCALING)
        scene = self.rpc('/get_planning_scene', GetPlanningScene, req, deadline).scene
        if (scene.is_diff or scene.robot_state.is_diff or scene.robot_state.attached_collision_objects):
            raise ValueError('FULL_EMPTY_TOOL_SCENE_REQUIRED')
        return scene

    def measured_box(self, scan, deadline, files):
        result = self.rpc('/luggage_detector/detect_luggage', DetectLuggage, DetectLuggage.Request(), deadline)
        files['detection.cdr'] = serialize_message(result)
        files['detection.json'] = encode(dict(success=result.success, message=result.message,
            count=len(result.luggage), boxes=[dict(id=b.id, stamp_ns=timestamp(b),
            height_valid=b.height_valid, top_surface_valid=b.top_surface_valid,
            height_source=b.height_source) for b in result.luggage]))
        if not result.success:
            raise ValueError(f'PICKUP_DETECTION_FAILED: {result.message or "NO_REASON"}')
        if len(result.luggage) != 1:
            raise ValueError(f'UNAMBIGUOUS_PICKUP_REQUIRED: count={len(result.luggage)}')
        [box] = result.luggage
        if (not box.height_valid or not box.top_surface_valid or box.height_source != box.HEIGHT_SOURCE_MEASURED_SUPPORT
                or not box.id or timestamp(box) <= scan.opened_ns):
            raise ValueError(f'MEASURED_PICKUP_REQUIRED: height_valid={box.height_valid} '
                             f'top_valid={box.top_surface_valid} height_source={box.height_source} '
                             f'fresh={timestamp(box) > scan.opened_ns} {result.message}')
        while monotonic() < deadline:
            for domain in reversed(self.domains):
                if domain.box_id == box.id and domain.header == box.header and domain.valid:
                    require_matching_detection(domain_from_message(domain), box, generation=domain.generation,
                                               contact_model_hash=domain.contact_model_hash)
                    if not 0 <= self.now()-timestamp(box) <= self.args.max_age_ms*10**6:
                        raise ValueError('STALE_PICKUP')
                    return box, domain
            self.executor.spin_once(timeout_sec=.02)
        raise TimeoutError('MATCHING_PICKUP_DOMAIN_UNAVAILABLE')

    def preview(self, scan, captured, request_id, files, deadline):
        args = self.args
        files['scene.cdr'] = serialize_message(self.scene(deadline))
        box, domain = self.measured_box(scan, deadline, files)
        files['domain.cdr'] = serialize_message(domain)
        (stamp, joints), window = self.measured_joints()
        files['stationary.json'] = encode(window)
        req = PrepareJointOperationV2.Request(request_id=request_id, observation_id=domain.domain_sha256,
            generation=domain.generation, detection=box, start_joints=list(joints), robot_state_stamp_valid=True,
            robot_state_stamp_ns=stamp, expected_model_sha256=self.launch['model_sha256'],
            expected_map_epoch=scan.epoch, expected_map_revision=captured.source.map_revision,
            geometry_hash=scan.geometry_hash, placement_task_mode=args.placement_mode,
            candidate_limit=args.candidate_limit, budget_s=args.prepare_budget_s)
        files['prepare.cdr'] = serialize_message(req)
        if not self.port.current(captured.source, deadline=deadline) or owner_id(self.node) != scan.owner_id:
            raise ValueError('HANDOFF_MAP_CHANGED')
        begin = monotonic()
        prepared = self.rpc('/joint_operation/prepare', PrepareJointOperationV2, req, deadline)
        files['prepare_timing.json'] = encode(dict(wall_s=monotonic()-begin, budget_s=req.budget_s,
            reason=prepared.reason, owner_elapsed_s=prepared.elapsed_s))
        files['prepared.cdr'] = serialize_message(prepared)
        files['trace.json'] = prepared.trace_json.encode()
        if not prepared.success:
            raise ValueError('PREPARE_REFUSED:' + prepared.reason)
        checked = self.rpc('/joint_operation/check_prepared', CheckPreparedOperationV2,
            CheckPreparedOperationV2.Request(plan=prepared.plan), deadline)
        files['checked.cdr'] = serialize_message(checked)
        plan = validate_plan(req, prepared, checked, captured)
        owner, calibration, validity = self.identity(deadline)
        if (owner != scan.owner_id or calibration != scan.calibration_sha256 or str(validity.epoch) != scan.epoch
                or validity.state != 'VALID' or not self.port.current(captured.source, deadline=deadline)):
            raise ValueError('PREVIEW_SOURCE_NO_LONGER_CURRENT')
        (_, current), final = self.measured_joints()
        files['stationary_end.json'] = encode(final)
        if any(abs(a-b) > args.stationary_tolerance_rad for a,b in zip(current, joints)):
            raise ValueError('ARM_MOVED_DURING_PREVIEW')
        files['scene_end.cdr'] = serialize_message(self.scene(deadline))
        return dict(status='PREVIEW_READY', session_id=scan.session_id, owner_id=owner, operator_id=scan.operator_id,
            calibration_sha256=calibration, scene_sha256=args.scene_sha256, request_id=request_id,
            arrival_id=box.id, observation_id=req.observation_id, generation=req.generation,
            placement_mode=req.placement_task_mode, plan_digest=plan.plan_digest, certificate_id=plan.certificate_id,
            model_sha256=req.expected_model_sha256, **source_receipt(captured.source))
