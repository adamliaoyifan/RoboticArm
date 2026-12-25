"""Single-box ROS actuator for the controlled PR09 Newton session."""
from contextlib import contextmanager
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from std_srvs.srv import Trigger
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_msgs.msg import VacuumState
from luggage_msgs.srv import VacuumCommandV2
from luggage_planning.attachment.attachment_frame_adapters import handle_vacuum_command_v2
from luggage_planning.attachment.vacuum_gate import VacuumGate
from luggage_planning.attachment.vacuum_instance_identity import actuator_instance_id
from luggage_description.frame_contracts import ContractError
from research.newton_scene.carryon import Instance, RigidState, SOLID_SHA
from research.newton_scene.continuity import capture, verify_switch
from research.newton_scene.motion_clearance import MeshDistances, surfaces
from research.newton_scene.motion_replay import model_inputs
from .contact_surface import ContactSurface, SUCTION_GAP_TOLERANCE_M
from .entity import Arrival, Measurement
from .inputs import RELEASE
from .pickup_departure import PickupDeparture
from .rigid import RigidHold
from .session import receive, send

FRAME = 'suction_contact_frame'


def tool(transform, local, velocity):
    pose = transform @ local
    rot = transform[:3, :3]
    return RigidState(pose[:3, 3], Rotation.from_matrix(pose[:3, :3]).as_quat(),
                      rot @ velocity[:3], rot @ velocity[3:])


def snapshot(seq, arrival, row):
    pose, twist = np.asarray(row['pose'], '<f4'), np.asarray(row['twist'], '<f4')
    key = arrival.model_name, arrival.generation
    body = Instance(*key, SOLID_SHA, RigidState(pose[:3], pose[3:], twist[:3], twist[3:]))
    return capture(seq, [body], key if row['held'] else None)


def check_switch(state, tcp, event):
    arrival = Arrival(**state['arrival'])
    op = event['operation']
    prior, before, after = (event[k] for k in ('prior', 'before', 'after'))
    if (event['arrival'] != state['arrival'] or state['seq'] != event['seq']
            or prior != dict(pose=state['pose'], twist=state['twist'], held=state['phase'] == 'HELD')
            or prior['pose'] != before['pose'] or prior['held'] != before['held']
            or op != 'attach' and before != prior):
        raise ValueError('disconnected solver handoff')
    verify_switch(snapshot(state['seq'], arrival, before), snapshot(state['seq'], arrival, after),
                  (arrival.model_name, arrival.generation), op, tcp)


@contextmanager
def payload_barrier():
    # Vacuum commands run synchronously on the step thread. The timer and
    # service response must be able to progress while that thread waits.
    import threading
    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from luggage_planning.attachment.observer_payload_mask import ObserverPayloadMaskBarrier

    from luggage_planning.motion.planning_scene_client import PlanningSceneClient

    node = rclpy.create_node('newton_payload_barrier')
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    barrier = ObserverPayloadMaskBarrier(node, ReentrantCallbackGroup(), FRAME)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        yield barrier, PlanningSceneClient(node, callback_group=ReentrantCallbackGroup())
    finally:
        executor.shutdown()
        thread.join()
        node.destroy_node()


class Vacuum:
    barrier = None
    planning_scene = None
    scene_revision = RELEASE
    geometry_policy = None
    pickup = None
    last_attach_record = None
    hold = None
    state = None
    brake = None
    pending = None
    departure = None
    mask = 'empty'

    def __init__(self, node, session, channel, output, scene, assets, ms, hello):
        self.session, self.channel = session, channel
        self.output = output
        self.arrival = Arrival(**hello['arrival'])
        if self.arrival != Arrival(f"carryon_{session.identity['epoch']}_1", 1):
            raise ValueError('unexpected pickup')
        self.scene = scene
        self.base = np.linalg.inv(scene.container) @ scene.base
        self.gate = VacuumGate()
        from ament_index_python.packages import get_package_share_directory
        config = Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml'
        self.contact_model = load_suction_contact_model(config)
        self.surface = ContactSurface.load(assets, ms, self.contact_model)
        if hello.get('until_saturation'):
            self.departure = PickupDeparture.load(output, hello, self.surface.points)
        geometry = {k:v for k,v in surfaces(*model_inputs(assets))
                    if k in ('uld', 'carryon', 'pedestal')}
        self.fixed = MeshDistances(geometry, [('carryon', 'uld'), ('carryon', 'pedestal')])
        self.placed = MeshDistances({"first": geometry['carryon'], "second": geometry['carryon']},
                                    [("first", "second")])
        self.signal = node.create_publisher(VacuumState, '/vacuum/state',
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_service(VacuumCommandV2, '/vacuum/command_v2', self.command)
        node.create_service(Trigger, '~/loss', self.loss)
        node.create_service(Trigger, '~/cancel_held', self.cancel)
        self.log = (output/'vacuum.jsonl').open('x', buffering=1)
        self.publish()

    def publish(self, reason=''):
        held = self.hold is not None
        self.signal.publish(VacuumState(attached=held, vacuum_on=held, fail_reason=reason))

    def interlock(self, target):
        if self.brake is not None and target is not None:
            return self.brake
        return target

    def rebind(self, arrival):
        """Adopt the next sequential arrival between cycles; identity only."""
        prefix = self.arrival.model_name.rsplit("_", 1)[0]
        if (self.hold is not None or self.brake is not None or self.pending is not None
                or arrival.generation != self.arrival.generation + 2
                or arrival.model_name != f"{prefix}_{arrival.generation}"):
            raise ValueError("invalid sequential arrival")
        self.arrival = arrival
        self.measurement = None
        self.last_attach_record = None
        self.mask = 'empty'
        self.publish()

    def sample(self, packet):
        tcp = tool(self.base, packet['tcp'], packet['velocity'])
        pose, twist = self.hold.sample(tcp)
        self.pending = pose, twist
        return dict(self.session.packet('rigid', packet['seq']), pose=pose, twist=twist,
                    arrival=vars(self.arrival))

    def placed_clearance(self, state, frame):
        """Closest approach of the held box to every already-placed body."""
        rows = state.get('bodies')
        count = len(self.pickup.cargo.placed) if self.pickup is not None else 0
        if not count or rows is None:
            return None
        worst = None
        for index in range(count):
            values = np.asarray(rows[index][:7], dtype=float)
            other = np.eye(4)
            other[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
            other[:3, 3] = values[:3]
            gap = self.placed.closest({'first': self.scene.container @ frame,
                                       'second': self.scene.container @ other})
            if worst is None or gap['gap_m'] < worst['gap_m']:
                worst = dict(gap, body=index)
        return worst

    def observe(self, state):
        held = self.hold is not None
        if state['arrival'] != vars(self.arrival) or (state['phase'] == 'HELD') != held:
            raise ValueError('unexpected physical owner')
        if held:
            if self.pending != (state['pose'], state['twist']):
                raise ValueError('stale held sample')
            self.pending = None
            frame = np.eye(4)
            frame[:3, :3] = Rotation.from_quat(state['pose'][3:]).as_matrix()
            frame[:3, 3] = state['pose'][:3]
            gap = self.fixed.closest({'carryon': self.scene.container @ frame})
            state['payload_clearance'] = gap
            placed = self.placed_clearance(state, frame)
            if placed is not None:
                state['placed_clearance'] = placed
            try:
                if placed is not None and placed['gap_m'] <= 0:
                    raise ValueError(f'held payload collision {placed}')
                if gap['gap_m'] <= 0:
                    raise ValueError(f'held payload collision {gap}')
                if self.departure is not None:
                    self.departure.observe(frame, state['seq'])
            except ValueError:
                (self.output / "collision.json").write_text(
                    json.dumps(dict(state, mask=self.mask), allow_nan=False))
                raise
        state['mask'] = self.mask
        self.state = state

    def tcp(self, base):
        return tool(base, self.state['base_fk'][FRAME], self.state['tcp_velocity'])

    def switch(self, operation, **fields):
        start = time.monotonic_ns()
        seq = self.session.seq
        request = dict(self.session.packet('switch', seq), arrival=vars(self.arrival),
                       operation=operation, **fields)
        send(self.channel, request)
        reply = receive(self.channel)
        self.session.check(reply, 'switched', seq)
        if reply['operation'] != operation:
            raise ValueError('wrong constraint receipt')
        check_switch(self.state, self.tcp(self.base), reply)
        reply.update(duration_ns=time.monotonic_ns()-start)
        self.event['switch'] = reply

    def attach(self, context):
        if context['model_name'] != self.arrival.model_name or self.state['phase'] != 'PICKUP':
            return False, 'wrong pickup'
        tcp = self.tcp(self.base)
        pose = self.state['pose']
        size = (.55, .4, .25)
        verdict = self.gate.evaluate(tcp.position_m, tcp.orientation_xyzw, pose[:3],
                                     size, 8., np.linalg.norm(size)/2)
        gap, plate = self.surface.gaps(pose[:3], pose[3:], tcp)
        self.event.update(suction_gap_tolerance_m=SUCTION_GAP_TOLERANCE_M,
                          gap_m=gap if np.isfinite(gap) else None, plate_m=plate,
                          gate=verdict.reason, margin=verdict.retention_margin if np.isfinite(verdict.retention_margin) else None)
        if (not verdict.ok or not -0.003 < gap <= SUCTION_GAP_TOLERANCE_M or not plate > 0
                or max(map(abs, self.state['dq'])) > 1.e-5 or not self.state['contacts']):
            return False, 'no supported suction contact'
        hold = RigidHold(tcp, pose)
        if self.departure is not None:
            self.departure.start(pose, self.state['seq'])
        if self.planning_scene is not None:
            # Move the pre-added measured object onto the tool by ID. A
            # second world REMOVE during the executor's carry diff fails.
            record = context['attach_record']
            geometry = record['conservative_geometry']
            box = record['box_pose']
            position, orientation = geometry.conservative_pose_at_box(
                box['position'], box['quaternion_xyzw'])
            ok, reason = self.planning_scene.attach_pickup_box(
                context['model_name'], position, orientation,
                geometry.conservative.dimensions_wdh, FRAME)
            if not ok:
                return False, 'scene attach refused: ' + reason
        _, twist = hold.sample(tcp)
        self.switch('attach', measurement=vars(self.measurement), twist=twist)
        self.event["impulse_Ns"] = (8. * np.subtract(twist[:3], self.state["twist"][:3])).tolist()
        if self.pickup is not None:
            cargo = self.pickup.cargo
            cargo.sync(self.arrival, self.measurement)
            cargo.attach(self.arrival)
            self.pickup.publish()
        self.hold = hold
        return True, 'seal confirmed'

    def detach(self, context):
        if self.hold is None or self.brake is not None:
            return False, 'no releasable cargo'
        if self.departure is not None and not self.departure.departed:
            return False, 'pickup platform not cleared'
        self.switch("release")
        if self.pickup is not None:
            self.pickup.cargo.release(self.arrival)
        self.hold = None
        if self.planning_scene is not None:
            ok, reason = self.planning_scene.detach_and_remove()
            if not ok:
                return False, 'scene release refused: ' + reason
        return True, "released"

    def command(self, request, response):
        if (not self.state or self.brake is not None
                or self.pickup is not None and self.pickup.cargo.current != self.arrival):
            response.message = 'unavailable'
            return response
        # The task label can be "detected_box". The observed candidates
        # identify the instance. Release binds to the admitted task record.
        try:
            bound = (actuator_instance_id(request) == self.arrival.model_name if request.enable
                     else self.last_attach_record and self.last_attach_record['box_id'] == request.box_id)
        except ContractError as exc:
            response.message = str(exc)
            return response
        if (request.enable == (self.hold is not None) or request.generation != self.arrival.generation
                or not bound):
            response.message = 'stale or duplicate request'
            return response
        self.event = dict(seq=self.session.seq, start_ns=time.monotonic_ns(),
                          request=serialize_message(request).hex(), before_mask=self.mask)
        if request.enable:
            box = request.measured_box
            stamp = box.header.stamp.sec + box.header.stamp.nanosec/1e9
            try:
                self.measurement = Measurement(box.width, box.depth, box.height,
                                               box.height_source, True, stamp)
            except ValueError:
                response.message = 'invalid measured geometry'
                return response

        def resolve(_):
            tcp = self.tcp(self.scene.base)
            return dict(contract_version=2, kind='pose', frame_id='world', length_unit='m',
                        time_basis='acquisition', scene_revision=self.scene_revision, request_id=request.request_id,
                        stamp_ns=self.state['sim_ns'], reference=FRAME,
                        orientation_semantics='tool_quaternion', position=tcp.position_m.tolist(),
                        quaternion_xyzw=tcp.orientation_xyzw.tolist())

        effect = 'attach' if request.enable else 'release'
        operation = f'{request.request_id}:{request.box_id}:{request.generation}:{effect}'
        if self.barrier is not None and not self.barrier.transition(1, operation):
            response.success = False
            response.message = 'OBSERVER_PAYLOAD_PENDING_BARRIER_REFUSED'
        else:
            response = handle_vacuum_command_v2(request, response, scene_revision=self.scene_revision,
                    generation=self.arrival.generation, resolve_tool=resolve, backend=self,
                    geometry_policy=self.geometry_policy)
        if self.barrier is not None and response.success:
            geometry = response.conservative_geometry if request.enable else None
            if (request.enable and not response.has_measured_attachment
                    or not self.barrier.transition(2 if request.enable else 0, operation, geometry)):
                response.success = False
                response.message = 'OBSERVER_PAYLOAD_CONFIRMATION_REFUSED_HOLD_STATE'
        if not response.success or request.enable and not response.has_measured_attachment:
            self.brake = self.state['q']
        self.mask = 'held' if self.hold is not None else 'empty'
        self.event.update(response=serialize_message(response).hex(), message=response.message)
        self.finish()
        return response

    def finish(self):
        self.publish()
        self.event.update(mask=self.mask, end_ns=time.monotonic_ns())
        self.log.write(json.dumps(self.event, allow_nan=False) + '\n')

    def stop(self, op, response):
        if self.hold is None or self.brake is not None:
            response.message = 'no active hold'
            return response
        self.event = dict(seq=self.session.seq, start_ns=time.monotonic_ns(), before_mask=self.mask)
        self.brake = self.state['q']
        self.switch(op)
        if op == 'drop':
            self.hold = None
            self.mask = 'empty'
        self.finish()
        response.success = True
        return response

    def loss(self, request, response):
        return self.stop('drop', response)

    def cancel(self, request, response):
        return self.stop('cancel_held', response)
