"""Replay the physical seal, measured footprint and release from matched VacuumCommandV2 evidence."""
from dataclasses import replace
from hashlib import sha256
import json
import math
from pathlib import Path
import time

from accept_simulation import read, require
from chain_records import iter_rows, read_payload, transition_steps


class _SealModel:
    def __init__(self, surface, container, contact, mass):
        import numpy as np
        from luggage_newton.truth_pickup import top_grid

        self.surface = surface
        self.mass = mass
        self.container = np.array(container)
        self.contact = contact
        self.grid = top_grid(surface.points, contact.cell_size_m)
        self.size = self.grid[1].round(6)

    def verify_footprint(self, pickup, goal, vacuum, evidence, request, result):
        import numpy as np
        from luggage_description.payload_geometry.transport import geometry_from_message
        from luggage_newton.entity import Arrival
        from luggage_newton.truth_pickup import sample
        from luggage_perception.frozen_suction_observation import FrozenSuctionObservations
        from luggage_perception.frozen_suction_service import binding_from_message
        from luggage_perception.ros_suction_domain import domain_to_message
        from luggage_planning.joint_operation.actual_contact import _matrix
        from luggage_planning.placement_prior.contracts import Transform

        detection, context = sample(dict(pickup, phase='PICKUP'), Arrival(**pickup['arrival']),
                                    self.container, self.grid, self.contact)
        require(detection == goal.detection and domain_to_message(context.domain) == goal.top_domain,
                'VACUUM_SEAL_PICKUP')
        binding = binding_from_message(request.binding)
        store = FrozenSuctionObservations(max_records=1, max_bytes=64*1024*1024, lifetime_s=10.)
        local = store.retain(goal.plan.request_id, goal.plan.observation_id, context)
        require(binding.retention_id and replace(local, retention_id=binding.retention_id) == binding,
                'VACUUM_SEAL_SAMPLES')
        geometry = geometry_from_message(vacuum.conservative_geometry)
        relative = _matrix(Transform(geometry.t_tool_box_translation,
                                     geometry.t_tool_box_quaternion_xyzw).inverse()).ravel()
        require(geometry.digest() == request.attachment_geometry_sha256 == result.attachment_geometry_sha256
                and tuple(request.measured_box_wdh) == geometry.measured_dimensions_wdh
                and np.array_equal(request.box_from_contact_frame, relative)
                and 0 < request.budget_s <= 10., 'VACUUM_SEAL_GEOMETRY')
        actual = store.check(local, attachment_geometry_sha256=geometry.digest(),
                             measured_box_wdh=geometry.measured_dimensions_wdh,
                             box_from_contact_frame=relative, current_model=self.contact,
                             deadline=time.monotonic() + request.budget_s)
        actual = replace(actual, binding_sha256=binding.digest())
        require(result.checked and result.accepted and actual.accepted and result.reason == actual.reason
                and tuple(result.world_from_contact_frame_at_observation) == actual.world_from_contact_frame_at_observation
                and result.quality_metrics_json == json.dumps(dict(actual.metrics), sort_keys=True, allow_nan=False)
                and result.normal_difference_rad == actual.normal_difference_rad
                and result.plane_height_offset_m == actual.plane_height_offset_m
                and actual.digest() == result.evidence_sha256 == evidence.actual_footprint_sha256,
                'VACUUM_SEAL_FOOTPRINT')


def _retained_bindings(prepare):
    from luggage_msgs.srv import RetainSuctionObservationV2
    from rclpy.serialization import deserialize_message

    binding = None
    for row in iter_rows(prepare/'boundaries.jsonl'):
        if row['boundary'] == 'observation_retain_response':
            retained = deserialize_message(read_payload(prepare, row), RetainSuctionObservationV2.Response)
            require(retained.retained and (binding is None or retained.binding == binding),
                    'VACUUM_SEAL_RETENTION')
            binding = retained.binding
        elif row['boundary'] == 'prepare_response':
            yield binding
            binding = None


def _check_seal_contact(journal, goal, evidence, response, pickup, model, bindings):
    from luggage_msgs.srv import CheckFrozenSuctionContactV2 as Check, RetainSuctionObservationV2 as Retain
    from rclpy.serialization import deserialize_message

    records = read(journal/'manifest.json')['records']
    start, = (i for i, r in enumerate(records) if r['file'].endswith('_stationary_vacuum_response_fields.json.gz'))
    end, = (i for i, r in enumerate(records) if r['file'].endswith('_stationary_attachment_evidence.gz'))
    exchanges = [(i, r) for i, r in enumerate(records) if start < i < end
                 and r['file'][6:].startswith(('actual_contact_', 'retain_'))]
    expected = (('retain_request', Retain.Request), ('retain_response', Retain.Response),
                ('actual_contact_request', Check.Request), ('actual_contact_response', Check.Response))
    require(len(exchanges) == len(expected) and all(
        r['file'] == f'{i:05d}_{label}.gz' and records[i-1]['monotonic_ns'] <= r['monotonic_ns']
        for (i, r), (label, _) in zip(exchanges, expected)), 'VACUUM_SEAL_INVENTORY')
    sent, retained, request, result = (deserialize_message(read_payload(journal, row), schema)
        for (_, row), (_, schema) in zip(exchanges, expected))
    binding = next(bindings, None)
    require(retained.retained and binding is not None
            and sent.expected_binding == retained.binding == request.binding == result.binding == binding
            and sent.detection == goal.detection and sent.request_id == goal.plan.request_id
            and sent.observation_id == sent.domain_sha256 == goal.plan.observation_id
            and sent.generation == goal.plan.generation
            and binding.binding_sha256 == evidence.frozen_binding_sha256, 'VACUUM_SEAL_BINDING')
    model.verify_footprint(pickup, goal, response, evidence, request, result)


def _vacuum_context(folder, hello):
    """Resolve the same world TCP, cargo frame and envelope policy as the actuator."""
    import numpy as np
    from luggage_description._share import description_config_path
    from luggage_description.operation_defaults import FrozenOperation
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_newton.assets import CARGO_MESH, require_release
    from luggage_newton.contact_surface import ContactSurface
    from luggage_newton.pickup_departure import PickupDeparture
    from luggage_planning.motion.offline_ik import Urdf
    from research.newton_scene.motion_clearance import surfaces
    from research.newton_scene.motion_replay import model_inputs
    from verify_live_decision import _attachment_limits

    launch = read(folder/'operation/launch.json')
    profile = FrozenOperation.restore(read(folder/'operation_profile.json'), launch['operation_config_sha256'])
    cargo, = (Path(name) for name in hello['loaded'] if name.endswith('/' + CARGO_MESH))
    require_release(cargo.parents[2], hello['assets_sha256'])
    root, report = model_inputs(cargo.parents[2])
    arm = Urdf((root/'fk/scene.urdf').read_text())
    base = arm.tcp(np.zeros(6), arm.path_to('elfin_base_link'))
    container_base = np.linalg.inv(report['frames']['container_link']) @ base
    model = load_suction_contact_model(description_config_path('suction_contact_model.yaml'))
    surface = ContactSurface.load(root, hello['dt_ns']//1_000_000, model)
    mass = read(root/'manifest.json')['box_model']['mass_kg']
    seal = _SealModel(surface, report['frames']['container_link'], model, mass)
    departure = PickupDeparture.load(folder, hello, surface.points)
    physics = _HeldPhysics(arm, seal.container, surfaces(root, report), departure)
    return launch['scene_revision'], base, container_base, _attachment_limits(folder, profile), seal, physics


def _vacuum_cdr(raw, expected, label):
    """DDS alignment bytes can differ between the client, server and retained copy."""
    from rclpy.serialization import deserialize_message, serialize_message

    wire = serialize_message(expected)
    require(len(raw) == len(wire) and raw[:4] == wire[:4], 'VACUUM_FRAMING:' + label)
    try:
        actual = deserialize_message(raw, type(expected))
    except (RuntimeError, ValueError, OverflowError) as exc:
        raise ValueError('VACUUM_DECODE:' + label) from exc
    require(actual == expected, 'VACUUM_PAYLOAD:' + label)


def _vacuum_messages(goal, attach, state, base, limits):
    """Reconstruct the issued command and successful receipt without an actuator."""
    from luggage_msgs.srv import VacuumCommandV2
    from luggage_newton.vacuum import FRAME, tool
    from luggage_planning.attachment import attachment_frame_adapters as adapter
    from luggage_planning.attachment.vacuum_instance_identity import actuator_instance_id
    from luggage_planning.place.place_service import pose_message

    plan = goal.plan
    request = VacuumCommandV2.Request(enable=attach, request_id=plan.request_id,
                                      scene_revision=plan.scene_revision, box_id=plan.box_id,
                                      generation=plan.generation)
    context = adapter._context(request, plan.scene_revision)
    if not attach:
        diagnostic = adapter.diagnostic_to_message({}, context, None)
        return request, VacuumCommandV2.Response(success=True, message='released', diagnostic=diagnostic), None

    request.measured_box = goal.detection
    require(actuator_instance_id(request) == plan.box_id, 'VACUUM_INSTANCE')
    pose = plan.world_from_pick_box
    identity = dict(contract_version=2, kind='pose', frame_id='world', length_unit='m',
                    time_basis='acquisition', request_id=plan.request_id, scene_revision=plan.scene_revision)
    request.box_pose = pose_message(dict(identity, stamp_ns=plan.observation_stamp_ns,
        reference='box_center', orientation_semantics='box_axis_pi',
        position=[pose.position.x, pose.position.y, pose.position.z],
        quaternion_xyzw=[pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]))
    box = adapter.pose_from_message(request.box_pose, 'detection', context)
    tcp = tool(base, state['base_fk'][FRAME], state['tcp_velocity'])
    measured = dict(identity, stamp_ns=state['sim_ns'], reference=FRAME, orientation_semantics='tool_quaternion',
                    position=tcp.position_m.tolist(), quaternion_xyzw=tcp.orientation_xyzw.tolist())
    seal = adapter.admit_attachment(measured, box, adapter.measured_dict(goal.detection, plan.box_id),
                                    None, plan.generation, plan.generation, plan.box_id, context)
    seal, grasp, geometry = adapter._encode_measured_attachment(seal, request, plan.scene_revision, limits)
    response = VacuumCommandV2.Response(success=True, message='seal confirmed',
        diagnostic=adapter.diagnostic_to_message(box, context, None), has_measured_attachment=True,
        measured_grasp=grasp, attached_box_wdh=list(seal['size_wdh']), conservative_geometry=geometry)
    return request, response, seal['conservative_geometry'].digest()


def _vacuum_stationary(journal, records, request, response, geometry):
    from luggage_planning.attachment.attachment_provider import MeasuredPose
    from luggage_planning.placement_prior.pick import transform_from_pose
    from luggage_planning.planning_contract.stationary_attachment import (
        StationaryAttachmentEvidence, measured_pose_digest)
    from rosidl_runtime_py.convert import message_to_ordereddict

    evidence = StationaryAttachmentEvidence(**json.loads(read_payload(journal, records['stationary_attachment_evidence'])))
    require(evidence.request_id == request.request_id and evidence.box_id == request.box_id
            and evidence.generation == request.generation and evidence.scene_revision == request.scene_revision
            and evidence.box_acquisition_stamp_ns == request.box_pose.identity.stamp_ns
            and evidence.tcp_confirmation_stamp_ns == response.measured_grasp.identity.stamp_ns
            and evidence.geometry_sha256 == geometry, 'VACUUM_STATIONARY_IDENTITY')
    box = transform_from_pose(request.box_pose.pose)
    tcp = box.compose(transform_from_pose(response.measured_grasp.pose))
    measured_box = MeasuredPose('world', box.translation, box.quaternion_xyzw, evidence.box_acquisition_stamp_ns)
    measured_tcp = MeasuredPose('suction_contact_frame', tcp.translation, tcp.quaternion_xyzw,
                                evidence.tcp_confirmation_stamp_ns)
    require(evidence.box_pose_sha256 == measured_pose_digest(measured_box)
            and evidence.tcp_pose_sha256 == measured_pose_digest(measured_tcp), 'VACUUM_STATIONARY_POSE')
    for side, message, digest in (('request', request, evidence.vacuum_request_sha256),
                                  ('response', response, evidence.vacuum_response_sha256)):
        name = 'stationary_vacuum_' + side
        _vacuum_cdr(read_payload(journal, records[name]), message, name)
        kind = type(message)
        fields = dict(ros_type=kind.__module__ + '.' + kind.__name__, fields=message_to_ordereddict(message))
        raw = read_payload(journal, records[name + '_fields.json'])
        require(json.dumps(fields, sort_keys=True, separators=(',', ':'), allow_nan=False).encode() == raw
                and sha256(raw).hexdigest() == digest, 'VACUUM_STATIONARY_FIELDS:' + side)
    return evidence


def _vacuum_records(journal, count, plan):
    """Count actual RPCs separately from the stationary qualification copies."""
    records = read(journal/'manifest.json')['records']
    expected = []
    if count:
        expected.extend(('confirm_attachment_request', 'confirm_attachment_response',
                         'stationary_vacuum_request', 'stationary_vacuum_response',
                         'stationary_vacuum_request_fields.json', 'stationary_vacuum_response_fields.json',
                         'stationary_attachment_evidence'))
    if count == 2:
        expected.extend(('confirm_release_request', 'confirm_release_response'))
    names = ('confirm_attachment_', 'confirm_release_', 'stationary_vacuum_', 'stationary_attachment_')
    selected = []
    stages = []
    for i, record in enumerate(records):
        file = record['file']
        if file.endswith('_stage.json.gz'):
            stage = json.loads(read_payload(journal, record))
            if stage['stage'] in ('VACUUM_EFFECT_PENDING', 'RELEASE_EFFECT_PENDING') or (
                    count and stage['stage'] in ('confirm_attachment', 'confirm_release')):
                stages.append((i, stage))
        if any(name in file for name in names):
            label = file[6:-3]
            require(file == f'{i:05d}_{label}.gz', 'VACUUM_RECORD_INDEX')
            selected.append((label, record))
    require(records and records[0]['file'] == '00000_execute_goal.gz'
            and [name for name, _ in selected] == expected and len(stages) == 2*count
            and {p.name for p in journal.iterdir() if any(name in p.name for name in names)}
            == {record['file'] for _, record in selected}, 'VACUUM_INVENTORY')
    commands = dict(selected)
    require(not count or len(plan.barriers) == 2, 'VACUUM_PLAN')
    for j in range(count):
        (begin, phase), (i, pending) = stages[2*j:2*j+2]
        name = 'confirm_release' if j else 'confirm_attachment'
        require(phase['stage'] == name
                and pending['stage'] == ('RELEASE_EFFECT_PENDING' if j else 'VACUUM_EFFECT_PENDING')
                and all(s['plan_digest'] == plan.plan_digest and s['may_have_payload'] is True
                        and type(s['index']) is int and s['index'] == plan.barriers[j].before_leg_index
                        and type(s['ros_stamp_ns']) is int for s in (phase, pending))
                and 0 < phase['ros_stamp_ns'] <= pending['ros_stamp_ns'], 'VACUUM_PHASE')
        require(records[i+1:i+3] == [commands[name+'_request'], commands[name+'_response']]
                and records[begin]['monotonic_ns'] <= records[i]['monotonic_ns'] <= records[i+1]['monotonic_ns'],
                'VACUUM_ISSUE_ORDER')
    return records[0], commands, [stage for _, stage in stages[1::2]]


def _check_vacuum_switch(event, before, after, attach, arrival, hello, container_base, seal):
    import numpy as np
    from chain_execution import check_switch
    from luggage_newton.contact_surface import SUCTION_GAP_TOLERANCE_M
    from luggage_newton.rigid import RigidHold
    from luggage_newton.vacuum import FRAME, tool
    from luggage_planning.attachment.vacuum_gate import VacuumGate

    switch = event['switch']
    seq = event['seq']
    start, end = event['start_ns'], event['end_ns']
    require(before and after and before['seq'] == seq == switch['seq'] and after['seq'] == seq + 1
            and before['arrival'] == after['arrival'] == switch['arrival'] == arrival
            and switch['kind'] == 'switched' and switch['world'] == hello['world']
            and switch['schema'] == hello['schema'] and switch['epoch'] == hello['epoch']
            and switch['dt_ns'] == hello['dt_ns'] and switch['sim_ns'] == seq * hello['dt_ns']
            and after['sim_ns'] == (seq + 1) * hello['dt_ns'] and after['epoch'] == hello['epoch']
            and switch['prior']['held'] is (not attach) and switch['before']['held'] is (not attach)
            and switch['after']['held'] is attach
            and (before['phase'], after['phase']) == (('PICKUP', 'HELD') if attach else ('HELD', 'RELEASED'))
            and before['mask'] == event['before_mask'] == ('empty' if attach else 'held')
            and after['mask'] == event['mask'] == ('held' if attach else 'empty')
            and all(type(t) is int for t in (seq, start, end, switch['duration_ns']))
            and before['received_ns'] <= start < end <= after['received_ns']
            and 0 < switch['duration_ns'] <= end - start, 'VACUUM_STEP')
    check_switch(before, event, not attach, container_base)
    require(switch['after'] == dict(switch['before'], held=attach), 'VACUUM_CONTINUITY')
    if attach:
        tcp = tool(container_base, before['base_fk'][FRAME], before['tcp_velocity'])
        size = seal.size
        pose = before['pose']
        gate = VacuumGate().evaluate(tcp.position_m, tcp.orientation_xyzw, pose[:3], size, seal.mass,
                                     np.linalg.norm(size)/2)
        gap, plate = seal.surface.gaps(pose[:3], pose[3:], tcp)
        require(gate.ok and gate.reason == event['gate'] and gate.retention_margin == event['margin']
                and event['suction_gap_tolerance_m'] == SUCTION_GAP_TOLERANCE_M
                and -0.003 < gap == event['gap_m'] <= SUCTION_GAP_TOLERANCE_M
                and plate == event['plate_m'] > 0 and max(map(abs, before['dq'])) <= 1.e-5,
                'VACUUM_CONTACT')
        hold = RigidHold(tcp, before['pose'])
        _, twist = hold.sample(tcp)
        require(list(twist) == switch['before']['twist']
                and event['impulse_Ns'] == (seal.mass * np.subtract(twist[:3], before['twist'][:3])).tolist(),
                'VACUUM_IMPULSE')
        return hold


class _HeldPhysics:
    fk_translation_error_m = 1e-6
    fk_rotation_error = 2e-6

    def __init__(self, arm, container, geometry, departure):
        import newton_distance
        import numpy as np
        from luggage_planning.motion.offline_ik import JOINTS

        joints = [arm.joints[name] for name in JOINTS]
        self.links = [joint['child'] for joint in joints]
        self.axes = np.stack([joint['axis'] for joint in joints])
        self.axes /= np.linalg.norm(self.axes, axis=1, keepdims=True)
        self.container = container
        self.departure = departure
        self.trees = {name: newton_distance.Tree(np.ascontiguousarray(points, dtype=float))
                      for name, points in geometry if name in ('carryon', 'uld', 'pedestal')}
        self.fixed_pose = self.fixed_hit = None

    def check_velocity(self, row):
        import numpy as np
        from luggage_newton.vacuum import FRAME

        code = f"VACUUM_TCP_VELOCITY:{row['seq']}"
        dq, twist = row['dq'], row['tcp_velocity']
        require(len(dq) == len(twist) == 6
                and all(type(x) in (int, float) and math.isfinite(x) for x in dq + twist), code)
        if not any(dq):
            require(not any(twist), code)
            return
        frames = row['base_fk']
        joints = np.asarray([frames[name] for name in self.links])
        lever = np.asarray(frames[FRAME])[:3, 3] - joints[:, :3, 3]
        rates = np.asarray(dq)
        omega = np.einsum('ijk,ik->ij', joints[:, :3, :3], self.axes) * rates[:, None]
        linear = np.cross(omega, lever).sum(axis=0)
        angular_error = self.fk_rotation_error * np.abs(rates)
        linear_error = 2 * self.fk_translation_error_m * np.abs(rates) + angular_error * np.linalg.norm(lever, axis=1)
        require(math.dist(twist[:3], linear) <= linear_error.sum()
                and math.dist(twist[3:], omega.sum(axis=0)) <= angular_error.sum(), code)

    def _closest(self, record, rotation, origin, targets, code):
        import newton_distance

        require(isinstance(record, dict) and type(record.get('gap_m')) in (int, float), code)
        bound = record['gap_m']
        require(0 < bound < math.inf, code)
        bound = math.nextafter(bound, math.inf)
        hit = None
        for label, index, relative, offset in targets:
            gap, p, q = newton_distance.distance(self.trees['carryon'], self.trees[label],
                                                 relative.tolist(), offset.tolist(), bound)
            require(0 < gap <= bound, code)
            if gap < bound:
                bound = gap
                hit = dict(pair=['carryon', label], gap_m=gap,
                           points=[(rotation @ point + origin).tolist() for point in (p, q)])
                if index is not None:
                    hit.update(pair=['first', 'second'], body=index)
        require(hit == record, code)
        return hit

    def start(self, row):
        self.departure.start(row['pose'], row['seq'])

    def check_clearance(self, row, releasing=False):
        import numpy as np
        from scipy.spatial.transform import Rotation

        count = row['arrival']['generation'] // 2
        poses = np.asarray([body[:7] for body in row['bodies'][:count]] + [row['pose']])
        frames = np.tile(np.eye(4), (count + 1, 1, 1))
        frames[:, :3, :3] = Rotation.from_quat(poses[:, 3:]).as_matrix()
        frames[:, :3, 3] = poses[:, :3]
        world = self.container @ frames
        rotations = Rotation.from_matrix(world[:, :3, :3]).as_matrix()
        origins = world[:, :3, 3]
        rotation, origin = rotations[-1], origins[-1]
        code = f"VACUUM_PAYLOAD_CLEARANCE:{row['seq']}"
        pose = tuple(row['pose'])
        if pose != self.fixed_pose:
            offset = -rotation.T @ origin
            fixed = ((name, None, rotation.T, offset) for name in ('uld', 'pedestal'))
            self.fixed_hit = self._closest(row.get('payload_clearance'), rotation, origin, fixed, code)
            self.fixed_pose = pose
        else:
            require(row.get('payload_clearance') == self.fixed_hit, code)
        code = f"VACUUM_PLACED_CLEARANCE:{row['seq']}"
        require(('placed_clearance' in row) == bool(count), code)
        if count:
            require(isinstance(row['placed_clearance'], dict)
                    and type(row['placed_clearance'].get('body')) is int, code)
            placed = (('carryon', i, rotation.T @ rotations[i], rotation.T @ (origins[i] - origin))
                      for i in range(count))
            self._closest(row['placed_clearance'], rotation, origin, placed, code)
        self.departure.observe(frames[-1], row['seq'])
        require(not releasing or self.departure.departed, f"VACUUM_PLATFORM_RELEASE:{row['seq']}")


class _HeldCargo:
    def __init__(self, container_base, changes, physics):
        self.container_base = container_base
        self.changes = changes
        self.physics = physics
        self.arrival = self.hold = None

    def step(self, row):
        seq = row['seq']
        if seq in self.changes:
            self.arrival, self.hold = self.changes[seq]
        if self.hold is not None or seq + 1 in self.changes:
            self.physics.check_velocity(row)
        if self.hold is None:
            phase = 'RELEASED' if row['arrival'] == self.arrival else 'PICKUP'
            require(row['phase'] == phase and row['mask'] == 'empty', f'VACUUM_HELD_OWNER:{seq}')
            if seq + 1 in self.changes:
                self.physics.start(row)
            return

        from luggage_newton.vacuum import FRAME, tool

        require(row['arrival'] == self.arrival and row['phase'] == 'HELD' and row['mask'] == 'held',
                f'VACUUM_HELD_OWNER:{seq}')
        tcp = tool(self.container_base, row['base_fk'][FRAME], row['tcp_velocity'])
        require(self.hold.sample(tcp) == (row['pose'], row['twist']), f'VACUUM_HELD_SAMPLE:{seq}')
        self.physics.check_clearance(row, releasing=seq + 1 in self.changes)


def check_vacuum(folder, arrivals, truth, terminal_effects):
    """Join each physical vacuum transition to its one issued execution command."""
    from luggage_msgs.action import ExecuteJointOperationV2
    from luggage_msgs.srv import PrepareJointOperationV2
    from rclpy.serialization import deserialize_message

    driver = folder/'operation/driver'
    facts = read(driver/'manifest.json')
    dispatch = {record['file']: record['wall_monotonic'] for record in facts['records']}
    events = iter_rows(folder/'vacuum.jsonl')
    loaded = len(arrivals) - 1
    require(len(facts['completed_boxes']) == loaded, 'VACUUM_COUNT')
    hello = read(folder/'hello.json')
    changes = {}
    container_base = physics = None
    if loaded or terminal_effects:
        revision, base, container_base, limits, seal, physics = _vacuum_context(folder, hello)
        bindings = _retained_bindings(driver.parent/'prepare')
    steps = transition_steps(folder, iter_rows(folder/'vacuum.jsonl'))
    prior = 0
    for i, (cycle, arrival, pickup) in enumerate(zip(facts['cycles'], arrivals, truth, strict=True)):
        count = 2 if i < loaded else terminal_effects
        if not count and not cycle.get('execute_records'):
            continue
        require(cycle.get('execute_records'), 'VACUUM_EXECUTION')
        sent, received = cycle['execute_records']
        goal = deserialize_message((driver/sent).read_bytes(), ExecuteJointOperationV2.Goal)
        plan = goal.plan
        journal, = (driver.parent/'execution').glob('*_' + plan.plan_digest[:16])
        issued, commands, stages = _vacuum_records(journal, count, plan)
        _vacuum_cdr(read_payload(journal, issued), goal, 'execute_goal')
        if not count:
            continue
        prepare = deserialize_message((driver/cycle['prepare_records'][0]).read_bytes(),
                                      PrepareJointOperationV2.Request)
        domain = goal.top_domain
        phases = [leg.phase for leg in plan.legs]
        require(plan.scene_revision == revision and plan.request_id == prepare.request_id
                and plan.request_id and prepare.detection == goal.detection
                and domain.valid and domain.header == goal.detection.header
                and plan.box_id == goal.detection.id == domain.box_id == domain.instance_id == arrival['model_name']
                and plan.generation == domain.generation == prepare.generation == arrival['generation']
                and plan.observation_id == domain.domain_sha256 == prepare.observation_id == pickup['domain']
                and plan.observation_stamp_valid and plan.observation_stamp_ns == pickup['sim_ns']
                and list(domain.box_wdh) == pickup['size'] ==
                [goal.detection.width, goal.detection.depth, goal.detection.height]
                and plan.world_from_pick_box == goal.detection.pose == domain.box_pose_world
                and [phase for k, phase in enumerate(phases) if not k or phase != phases[k-1]]
                == ['pick', 'carry', 'retreat']
                and [(b.before_leg_index, b.event) for b in plan.barriers]
                == [(phases.index('carry'), 'attachment_confirmed'), (phases.index('retreat'), 'release_confirmed')]
                and (i == loaded or (cycle['request_id'] == plan.request_id
                     and cycle['plan_digest'] == cycle['box_receipt']['receipt_id'] == plan.plan_digest)),
                'VACUUM_PLAN')
        for j, stage in enumerate(stages):
            attach = j == 0
            event = next(events, None)
            require(event is not None, 'VACUUM_COUNT')
            name = 'confirm_attachment' if attach else 'confirm_release'
            req, res = commands[name+'_request'], commands[name+'_response']
            require(prior < event['seq'] and pickup['sim_ns'] < event['switch']['sim_ns']
                    and stage['ros_stamp_ns'] <= event['switch']['sim_ns']
                    and all(type(r['monotonic_ns']) is int for r in (issued, req, res))
                    and 0 < dispatch[sent] <= issued['monotonic_ns']/1e9
                    and issued['monotonic_ns'] <= req['monotonic_ns'] <= event['start_ns']
                    and event['end_ns'] <= res['monotonic_ns']
                    and res['monotonic_ns']/1e9 <= dispatch[received] < math.inf, 'VACUUM_ISSUE')
            prior = event['seq']
            before = next((row for row in steps if row['seq'] >= prior), None)
            after = next(steps, None)
            hold = _check_vacuum_switch(event, before, after, attach, arrival, hello, container_base, seal)
            changes[prior + 1] = arrival, hold
            request, response, geometry = _vacuum_messages(goal, attach, before, base, limits)
            require(event['message'] == response.message, 'VACUUM_STATUS')
            for side, record, message in (('request', req, request), ('response', res, response)):
                _vacuum_cdr(read_payload(journal, record), message, name + '_' + side)
                require(isinstance(event[side], str), 'VACUUM_ENCODING')
                raw = bytes.fromhex(event[side])
                require(event[side] == raw.hex(), 'VACUUM_ENCODING')
                _vacuum_cdr(raw, message, 'bridge_' + side)
            if attach:
                evidence = _vacuum_stationary(journal, commands, request, response, geometry)
                _check_seal_contact(journal, goal, evidence, response, pickup, seal, bindings)
    require(next(events, None) is None, 'VACUUM_COUNT')
    return _HeldCargo(container_base, changes, physics)
