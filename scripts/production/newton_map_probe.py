"""Drive the PR09c controlled cycle against the live N04 dynamic LiDAR OCC graph.

Attaches to a world started elsewhere on isolated ROS 88. The bridge owns
controller spawning (both spawners start when sensors are enabled); this probe
only polls ListControllers until both are active, and assumes TF from
robot_state_publisher. The C++ OCC owner under /uld_occ_observer is started
elsewhere and only consumed here. Box identity comes from the transient-local
/luggage/current_box payload (schema=2, id, generation); the vacuum contract
is pinned to the PR09c release revision (luggage_newton.inputs.RELEASE). This
driver sends every /luggage/observation/set_payload_mask barrier transition
itself per the SetObserverPayloadMask contract: NONE at startup, PENDING
before each physical attach/release effect, ATTACHED with the measured
conservative box after attach, NONE only after a PENDING release. A refused
transition stops the probe without authorizing a new mask.

    newton_map_probe.py OUTPUT ASSETS --variant A|B [--camera-only]
        [--drop-offset-x M] [--drop-offset-y M] [--survey-dwell-s S]

Variant A drops at the PR09c release waypoint. Variant B offsets the release
drop in world x/y and prechecks reachability with deterministic offline IK
before any motion. --camera-only runs the PR10 camera observe probe followed
by the same vacuum cycle without the map surveys.

Outputs (names arbitrary, fixed here): manifest.json, timeline.jsonl,
fjt.json, graph.json, map.json, receipts.jsonl, camera.json.
"""
import argparse
import json
import os
import time
import traceback
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from luggage_newton.inputs import RELEASE
from luggage_planning.motion.offline_ik import Urdf, refine_to_pose

ROUTE = '16-clock/4b8c6c79/dev01/cycleSettled5/route.txt'
FK_REPORT = Path('fk/report.json')
SCENE_URDF = Path('fk/scene.urdf')
TOOL_LINK = 'suction_contact_frame'
PORTAL_ROLE = 'portal_observe_sim'
PLAN_ROLES = ['portal_survey'] + [str(i) for i in range(1, 9)] \
    + ['r7', 'r6', 'r5', 'r4', 'portal_after_release', 'home']
SEGMENT_S = {1: 1.8, 2: .85, 3: .85, 4: 1., 5: 5., 6: 1.6, 7: 1.4, 8: 2.8,
             'r7': 1., 'r6': 1.4, 'r5': 1.6, 'r4': 5., 'portal_survey': 5.0,
             'portal_after_release': 5.0, 'home': 1.9}
BOX_WDH = (.55, .4, .25)
PICKUP_POSITION = [1., 0., .984]
RELEASE_FRACTION = .53
MASK_NONE, MASK_PENDING, MASK_ATTACHED = 0, 1, 2
MASK_STARTUP_ID = 'newton-map-probe-startup'
MASK_SERVICE = '/luggage/observation/set_payload_mask'
CAMERA_TOPICS = {'color': '/camera/color/image_raw',
                 'depth': '/camera/depth/image_meters',
                 'color_info': '/camera/color/camera_info',
                 'depth_info': '/camera/depth/camera_info'}


class ProbeBlocked(AssertionError):
    """A run condition the live world failed to provide; diagnostics are dumped."""


def require_ros88(env=None):
    env = os.environ if env is None else env
    if env.get('ROS_LOCALHOST_ONLY') != '1' or env.get('ROS_DOMAIN_ID') != '88':
        raise SystemExit('isolated ROS 88 required')


def current_box_identity(text):
    """Parse the transient-local /luggage/current_box payload (schema=2)."""
    row = json.loads(text)
    if row.get('schema') != 2 or not row.get('id') or int(row.get('generation', 0)) < 1:
        raise ValueError('unexpected /luggage/current_box payload: %s' % text[:200])
    return dict(model_name=row['id'], generation=int(row['generation']))


def mask_request(state, operation_id, tool_frame='', geometry=None):
    return dict(state=state, operation_id=operation_id, tool_frame=tool_frame,
                geometry=geometry)


def load_inputs(assets, route):
    fk = json.loads((assets/FK_REPORT).read_bytes())['validation']
    names = fk['joint_order']
    assert len(names) == 6
    rows = np.loadtxt(route).tolist()
    assert len(rows) == 9 and all(len(row) == 6 for row in rows)
    rows[8][5] += .01
    return dict(names=names, rows=rows, portal=[float(v) for v in fk['poses'][PORTAL_ROLE]['values']],
                urdf_xml=(assets/SCENE_URDF).read_text())


def build_route(inputs, variant, release_row=None):
    rows = inputs['rows']
    assert release_row is None or len(release_row) == 6
    plan = {'portal_survey': inputs['portal'],
            'portal_after_release': inputs['portal'],
            'home': list(rows[0])}
    for i in range(1, 9):
        plan[str(i)] = list(release_row) if i == 8 and release_row is not None else list(rows[i])
    for i in (7, 6, 5, 4):
        plan['r%d' % i] = list(rows[i])
    assert variant in ('A', 'B')
    return [(role, plan[role]) for role in PLAN_ROLES]


def offset_release(urdf_xml, base_q, dx, dy, tool_link=TOOL_LINK):
    """World x/y offset of the release TCP, gated by deterministic offline IK."""
    if dx == 0. and dy == 0.:
        return list(base_q), dict(ok=True, pos_err_m=0., rot_err_rad=0., moved_m=0.)
    from scipy.spatial.transform import Rotation
    urdf = Urdf(urdf_xml)
    path = urdf.path_to(tool_link)
    base = np.asarray(base_q, dtype=float)
    tf = urdf.tcp(base, path)
    target = tf.copy()
    target[:3, 3] += [dx, dy, 0.]
    quat = Rotation.from_matrix(tf[:3, :3]).as_quat().tolist()
    joints, info = refine_to_pose(urdf, path, target[:3, 3], quat, base)
    info['moved_m'] = float(np.linalg.norm(target[:3, 3]-tf[:3, 3]))
    if joints is None:
        raise ProbeBlocked('offset release unreachable by offline IK: %s' % info)
    return [float(v) for v in joints], info


def vacuum_request(identity, stamp_ns, enable):
    from luggage_msgs.srv import VacuumCommandV2
    from luggage_planning.place.place_service import pose_message
    req = VacuumCommandV2.Request(enable=enable, request_id='attach' if enable else 'release',
                                  box_id=identity['model_name'], generation=identity['generation'],
                                  scene_revision=RELEASE)
    if enable:
        req.box_pose = pose_message(dict(
            contract_version=2, kind='pose', frame_id='world', length_unit='m',
            stamp_ns=stamp_ns, time_basis='acquisition', scene_revision=req.scene_revision,
            request_id=req.request_id, reference='box_center', orientation_semantics='box_axis_pi',
            position=PICKUP_POSITION, quaternion_xyzw=[0., 0., 0., 1.]))
        box = req.measured_box
        box.id = req.box_id
        box.header.frame_id = 'world'
        box.header.stamp.sec, box.header.stamp.nanosec = divmod(stamp_ns, 10**9)
        box.pose = req.box_pose.pose
        box.width, box.depth, box.height = BOX_WDH
        box.height_source = 1
        box.height_valid = True
    return req


def receipt_record(msg, wall_ns):
    return dict(wall_ns=wall_ns, status=msg.status, sensor_id=msg.sensor_id,
                observation_id=msg.observation_id, input_stamp_ns=msg.input_stamp_ns,
                callback_enter_ns=msg.callback_enter_ns,
                identity=dict(epoch=msg.identity.epoch, map_revision=msg.identity.map_revision,
                              observed_revision=msg.identity.observed_revision,
                              geometry_hash=msg.identity.geometry_hash),
                raw_points=msg.raw_points, accepted_points=msg.accepted_points,
                free_keys=msg.free_keys, hit_keys=msg.hit_keys, changed_keys=msg.changed_keys,
                occupancy_changed_keys=msg.occupancy_changed_keys,
                rebuilt_blocks=msg.rebuilt_blocks)


def integrated_after(records, wall_ns):
    return [r for r in records if r['status'] == 'INTEGRATED' and r['wall_ns'] >= wall_ns]


def require_progress(before, after):
    for key in ('map_revision', 'observed_revision'):
        if after.get(key, 0) <= before.get(key, 0):
            raise ProbeBlocked('OCC %s did not advance: %r -> %r' % (key, before, after))


def camera_verdict(counts, min_frames):
    missing = {k: counts.get(k, 0) for k in CAMERA_TOPICS if counts.get(k, 0) < min_frames}
    if missing:
        raise ProbeBlocked('camera streams below %d frames in observe window: %r'
                           % (min_frames, missing))


def validity_brief(msg):
    return dict(state=msg.state, epoch=msg.epoch, generation=msg.generation, reason=msg.reason,
                map_revision=msg.map_revision, observed_revision=msg.observed_revision,
                last_integrated_stamp_ns=msg.last_integrated_stamp_ns,
                geometry_hash=msg.geometry_hash, config_digest=msg.config_digest,
                clock_domain=msg.clock_domain)


class Timeline(object):
    def __init__(self, path):
        self._file = path.open('w')

    def append(self, sim_ns, phase, kind, **detail):
        row = dict(wall_ns=time.monotonic_ns(), sim_ns=sim_ns, phase=phase, kind=kind, **detail)
        self._file.write(json.dumps(row)+'\n')
        self._file.flush()
        return row

    def close(self):
        self._file.close()


def wait_sources(node, deadline):
    """DDS may discover an endpoint before the ROS graph has its node name."""
    while True:
        clocks = [p.node_name for p in node.get_publishers_info_by_topic('/clock')]
        joints = node.count_publishers('/joint_states')
        if clocks == ['newton_world'] and joints == 1:
            return
        if (len(clocks) > 1 or joints > 1 or
                clocks and clocks[0] not in ('_NODE_NAME_UNKNOWN_', 'newton_world') or
                time.monotonic() >= deadline):
            raise ProbeBlocked(f'expected one newton_world clock and one joint source, saw {clocks}, {joints}')
        rclpy.spin_once(node, timeout_sec=.02)


class Probe(object):
    def __init__(self, out, inputs, args, node):
        self.out, self.inputs, self.args, self.node = out, inputs, args, node
        self.names = inputs['names']
        self.timeline = Timeline(out/'timeline.jsonl')
        self.samples, self.events, self.receipts, self.receipts_vacuum = [], [], [], []
        self.signals, self.phases, self.camera_counts = [], [], {}
        self.identity = None
        self.map_pre = self.map_post = None
        self.graph = {}
        self.verdict = 'RUNNING'

    def sim_ns(self):
        return self.samples[-1]['t'] if self.samples else 0

    def phase(self, name):
        row = self.timeline.append(self.sim_ns(), name, 'begin')
        self.phases.append(dict(phase=name, begin=row['wall_ns'], end=None, ok=False))
        return len(self.phases)-1

    def done(self, index, **detail):
        self.phases[index].update(end=time.monotonic_ns(), ok=True)
        self.timeline.append(self.sim_ns(), self.phases[index]['phase'], 'ok', **detail)

    def spin(self, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def wait_controllers(self):
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        assert client.wait_for_service(timeout_sec=15.), 'controller_manager missing'
        deadline = time.monotonic()+self.args.controller_timeout_s
        states = {}
        while True:
            states = {c.name: c.state for c in self.call(
                client, ListControllers.Request()).controller}
            if states.get('joint_state_broadcaster') == 'active' \
                    and states.get('elfin_arm_controller') == 'active':
                break
            assert time.monotonic() < deadline, 'controllers not active: %r' % states
            time.sleep(.5)
        wait_sources(self.node, deadline)
        return states

    def pull_identity(self):
        from rclpy.qos import DurabilityPolicy
        from std_msgs.msg import String
        self.node.create_subscription(String, '/luggage/current_box', self._current_box,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic()+15.
        while self.identity is None:
            assert time.monotonic() < deadline, 'no schema=2 arrival on /luggage/current_box'
            rclpy.spin_once(self.node, timeout_sec=.2)
        return self.identity

    def _current_box(self, msg):
        if self.identity is None:
            try:
                self.identity = current_box_identity(msg.data)
            except (ValueError, json.JSONDecodeError) as exc:
                self.timeline.append(self.sim_ns(), 'identity', 'rejected', error=str(exc))

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=15.)
        assert future.done(), 'service call timed out'
        return future.result()

    def map_preflight(self):
        from luggage_msgs.srv import SetObserverPayloadMask
        from std_msgs.msg import String
        from uld_occ_observer.msg import UpdateReceipt
        from uld_occ_observer.srv import GetObservationStatus, GetValidity
        self.node.create_subscription(UpdateReceipt, '/uld_occ_observer/receipts',
                                      self._receipt, 1024)
        self.node.create_subscription(
            String, '/uld_occ_observer/validity', self._validity,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.map_srvs = {'get_validity': GetValidity, 'get_observation_status': GetObservationStatus}
        for name in self.map_srvs:
            client = self.node.create_client(self.map_srvs[name], '/uld_occ_observer/'+name)
            assert client.wait_for_service(timeout_sec=self.args.map_timeout_s), \
                'unique OCC owner service /uld_occ_observer/%s missing' % name
            setattr(self, name, client)
        self.mask_client = self.node.create_client(SetObserverPayloadMask, MASK_SERVICE)
        assert self.mask_client.wait_for_service(timeout_sec=self.args.map_timeout_s), \
            'production front end %s missing' % MASK_SERVICE
        self.mask(mask_request(MASK_NONE, MASK_STARTUP_ID))
        validity = validity_brief(self.call(self.get_validity, GetValidity.Request()))
        status = self.call(self.get_observation_status, GetObservationStatus.Request())
        return dict(validity=validity, status_message=status.status,
                    last_receipt=dict(status=msg_brief(status.receipt)))

    def mask(self, request):
        from luggage_msgs.srv import SetObserverPayloadMask
        req = SetObserverPayloadMask.Request()
        req.state = request['state']
        req.operation_id = request['operation_id']
        req.tool_frame = request.get('tool_frame', '')
        if request.get('geometry') is not None:
            from luggage_description.payload_geometry.transport import geometry_from_message
            geometry_from_message(request['geometry'])
            req.geometry = request['geometry']
        resp = self.call(self.mask_client, req)
        self.timeline.append(self.sim_ns(), 'payload_mask', request['operation_id'],
                             state=request['state'], accepted=bool(resp.accepted),
                             reason=resp.reason)
        if not resp.accepted:
            raise ProbeBlocked('payload mask %s refused for %s: %s'
                               % (request['state'], request['operation_id'], resp.reason))

    def _receipt(self, msg):
        self.receipts.append(receipt_record(msg, time.monotonic_ns()))

    def _validity(self, msg):
        self.timeline.append(self.sim_ns(), 'map', 'validity', json=str(msg.data)[:400])

    def camera_probe(self):
        self.node.create_subscription(Image, CAMERA_TOPICS['color'],
                                      lambda m: self._camera('color', m), 10)
        self.node.create_subscription(Image, CAMERA_TOPICS['depth'],
                                      lambda m: self._camera('depth', m), 10)
        self.node.create_subscription(CameraInfo, CAMERA_TOPICS['color_info'],
                                      lambda m: self._camera('color_info', m), 10)
        self.node.create_subscription(CameraInfo, CAMERA_TOPICS['depth_info'],
                                      lambda m: self._camera('depth_info', m), 10)
        self.spin(2.0)
        camera_verdict(dict(self.camera_counts), self.args.camera_min_frames)
        return dict(self.camera_counts)

    def _camera(self, name, msg):
        self.camera_counts[name] = self.camera_counts.get(name, 0)+1
        if name in ('color', 'depth') and self.camera_counts[name] == 1:
            self.timeline.append(self.sim_ns(), 'camera', 'first_'+name,
                                 stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                                 width=getattr(msg, 'width', 0), height=getattr(msg, 'height', 0))

    def dwell(self, role):
        start_wall = time.monotonic_ns()
        start_sim = self.samples[-1]['t']
        deadline = time.monotonic()+30.
        while self.samples[-1]['t'] < start_sim+int(self.args.survey_dwell_s*1e9):
            assert time.monotonic() < deadline, 'clock stalled during %s dwell' % role
            rclpy.spin_once(self.node, timeout_sec=.05)
        return start_wall, self.samples[-1]['t']

    def survey(self, role):
        # Cover the gaps between the Mid-360 elevation rings. Both variants
        # use the same two flanking stops and finish at the calibrated pose.
        for offset in (-.055, .055, 0.):
            q = self.inputs['portal'].copy()
            q[0] += offset
            self.move(f'{role}_view_{offset}', q, 1.4)
            if offset:
                begin = self.sim_ns()
                wall, _ = self.dwell(role)
                if not any(r['input_stamp_ns'] > begin + 100_000_000
                           for r in integrated_after(self.receipts, wall)):
                    raise ProbeBlocked('missing acquisition at survey stop')

        from luggage_mapping.observer import (ObserverConfiguration, OBSERVER_PAGE_CELLS,
                                              admit_response, identity_record)
        from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReadMeasuredTop, ReleaseSnapshot

        begin_ns = self.sim_ns()
        wall, _ = self.dwell(role)
        # A 100 ms scan must have begun after arrival at the survey pose.
        found = [r for r in integrated_after(self.receipts, wall)
                 if r['input_stamp_ns'] > begin_ns + 100_000_000]
        if not found:
            raise ProbeBlocked(f'no fresh integrated scan during {role}')
        record = found[-1]
        paths = list(self.args.map_owner.glob('*/geometry.yaml'))
        if len(paths) != 1:
            raise ProbeBlocked('expected one observer configuration')
        config = ObserverConfiguration.load(paths[0], paths[0].with_name('observer.yaml'))
        if not config.measured_top or config.resolution_m != .02:
            raise ProbeBlocked('expected 20 mm bounded surface map')
        nx, ny, _ = config.dimensions_xyz

        def invoke(name, service, **args):
            client = self.node.create_client(service, '/uld_occ_observer/'+name)
            try:
                if not client.wait_for_service(timeout_sec=3.):
                    raise ProbeBlocked('missing observer service '+name)
                return self.call(client, service.Request(**args))
            finally:
                self.node.destroy_client(client)

        epoch = record['identity']['epoch']
        lease = invoke('get_snapshot', GetSnapshot, expected_epoch=epoch,
                       max_age_ms=1000, allow_stale=False)
        if lease.status != 'OK' or not lease.handle:
            raise ProbeBlocked('snapshot refused: '+lease.status)
        try:
            identity = identity_record(lease.identity)
            generation = lease.validity.generation
            admit_response(lease, identity, generation)
            if (lease.stale or lease.age_ns > 1_000_000_000 or identity['epoch'] != epoch
                    or identity['config_digest'] != config.config_digest
                    or identity['geometry_hash'] != config.descriptor()['geometry_hash']
                    or identity['last_integrated_stamp_ns'] < record['input_stamp_ns']):
                raise ProbeBlocked('snapshot does not include new survey')
            columns = {}
            for name, service, fields in (
                    ('read_surface', ReadSurface, ('x', 'y', 'active_count', 'sensor_known_count',
                                                   'known_count', 'has_occupied', 'top_z')),
                    ('read_measured_top', ReadMeasuredTop, ('has_measured_top', 'measured_top_z'))):
                for cursor in range(0, nx*ny, OBSERVER_PAGE_CELLS):
                    page = invoke(name, service, handle=lease.handle, cursor=cursor,
                                  limit=OBSERVER_PAGE_CELLS)
                    admit_response(page, identity, generation)
                    end = min(cursor + OBSERVER_PAGE_CELLS, nx*ny)
                    if (page.next_cursor != end or page.done != (end == nx*ny)
                            or any(len(getattr(page, f)) != end-cursor for f in fields)):
                        raise ProbeBlocked('invalid '+name+' page')
                    for f in fields:
                        columns.setdefault(f, []).extend(getattr(page, f))
            if len(set(zip(columns['x'], columns['y']))) != nx*ny:
                raise ProbeBlocked('duplicate surface column')
            np.savez_compressed(self.out/(role+'.npz'), **columns)
            self.timeline.append(self.sim_ns(), role, 'snapshot', identity=identity,
                                 generation=generation, scan=record, age_ns=lease.age_ns)
            return dict(integrated=len(found), identity=identity)
        finally:
            reply = invoke('release_snapshot', ReleaseSnapshot, handle=lease.handle)
            if reply.status != 'OK':
                raise ProbeBlocked('lease release failed: '+reply.status)

    def move(self, role, q, seconds, action=None):
        msg = FollowJointTrajectory.Goal()
        msg.trajectory.joint_names = self.names
        msg.trajectory.points = [JointTrajectoryPoint(
            positions=q, velocities=[0.]*6, accelerations=[0.]*6,
            time_from_start=Duration(sec=int(seconds), nanosec=round(seconds % 1*1e9)))]
        goal = self.wait(self.client.send_goal_async(msg))
        assert goal.accepted, 'FJT goal rejected at %s' % role
        result = goal.get_result_async()
        if action == 'release':
            start = self.samples[-1]['t']
            deadline = time.monotonic()+10
            while self.samples[-1]['t'] < start+int(seconds*RELEASE_FRACTION*1e9):
                assert time.monotonic() < deadline
                rclpy.spin_once(self.node, timeout_sec=.03)
            assert max(map(abs, self.samples[-1]['dq'])) > 1e-4, 'stationary release'
            self.release_at()
        r = self.wait(result)
        self.events.append(dict(role=role, target=q, action=action, status=r.status,
                                code=r.result.error_code, actual=self.samples[-1]))
        self.timeline.append(self.sim_ns(), 'motion', role, status=r.status,
                             code=r.result.error_code)
        assert r.status == GoalStatus.STATUS_SUCCEEDED and r.result.error_code == 0, \
            'segment %s failed: status=%s code=%s' % (role, r.status, r.result.error_code)
        assert np.max(np.abs(np.subtract(self.samples[-1]['q'], q))) < .01, \
            'endpoint miss at %s' % role

    def wait(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=30.)
        assert future.done(), 'action/service future incomplete'
        return future.result()

    def vacuum(self, enable):
        from luggage_msgs.msg import VacuumState
        from luggage_msgs.srv import VacuumCommandV2
        from rclpy.serialization import serialize_message
        if not self.signals:
            self.node.create_subscription(VacuumState, '/vacuum/state', self._signal,
                                          QoSProfile(depth=10,
                                                     durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.spin(.3)
        req = vacuum_request(self.identity, self.samples[-1]['t'], enable)
        client = self.node.create_client(VacuumCommandV2, '/vacuum/command_v2')
        assert client.wait_for_service(timeout_sec=5.), '/vacuum/command_v2 missing'
        start = time.monotonic_ns()
        resp = self.wait(client.call_async(req))
        self.receipts_vacuum.append(dict(path='/vacuum/command_v2', start=start,
                                         end=time.monotonic_ns(),
                                         request=serialize_message(req).hex(),
                                         response=serialize_message(resp).hex(),
                                         message=resp.message))
        self.timeline.append(self.sim_ns(), 'vacuum', 'attach' if enable else 'release',
                             success=resp.success, message=resp.message)
        assert resp.success and resp.has_measured_attachment == enable, resp.message
        return resp.conservative_geometry

    def settle_then_attach(self):
        deadline = time.monotonic()+2
        first = self.samples[-1]['t']
        while self.samples[-2]['t'] <= first or any(self.samples[-2]['dq']) \
                or any(self.samples[-1]['dq']):
            assert time.monotonic() < deadline, 'not settled before suction'
            rclpy.spin_once(self.node, timeout_sec=.02)
        if not self.args.camera_only:
            self.mask(mask_request(MASK_PENDING, '%s-attach' % self.args.variant))
        geometry = self.vacuum(True)
        if self.args.camera_only:
            return
        self.mask(mask_request(MASK_ATTACHED, '%s-attach' % self.args.variant, TOOL_LINK,
                               geometry))

    def release_at(self):
        if self.args.camera_only:
            self.vacuum(False)
            return
        self.mask(mask_request(MASK_PENDING, '%s-release' % self.args.variant))
        self.vacuum(False)
        self.mask(mask_request(MASK_NONE, '%s-release' % self.args.variant))

    def _sample(self, msg):
        order = [msg.name.index(k) for k in self.names]
        self.samples.append(dict(
            received_ns=time.monotonic_ns(),
            t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
            q=[msg.position[i] for i in order], dq=[msg.velocity[i] for i in order]))

    def _signal(self, msg):
        self.signals.append(dict(held=msg.attached, on=msg.vacuum_on,
                                 ns=time.monotonic_ns()))

    def run(self):
        index = self.phase('graph')
        self.graph = dict(controllers=self.wait_controllers(),
                          clocks=self.node.count_publishers('/clock'),
                          joint_states=self.node.count_publishers('/joint_states'))
        self.done(index, **self.graph)
        self.node.create_subscription(JointState, '/joint_states', self._sample, 100)
        self.client = ActionClient(self.node, FollowJointTrajectory,
                                   '/elfin_arm_controller/follow_joint_trajectory')
        assert self.client.wait_for_server(timeout_sec=10.), 'FJT server missing'
        self.spin(.5)
        assert self.samples, 'no joint states after controllers active'
        release = None
        if self.args.variant == 'B':
            release, report = offset_release(self.inputs['urdf_xml'], self.inputs['rows'][8],
                                             self.args.drop_offset_x, self.args.drop_offset_y)
            self.timeline.append(self.sim_ns(), 'route', 'offset', result=report, joints=release)
        plan = build_route(self.inputs, self.args.variant, release)
        self.identity = self.pull_identity()
        if self.args.camera_only:
            index = self.phase('camera_probe')
            before = self.camera_probe()
            self.done(index, **before)
        else:
            index = self.phase('map_preflight')
            self.map_pre = self.map_preflight()
            self.done(index, **self.map_pre)
            index = self.phase('empty_survey')
            self.move(plan[0][0], plan[0][1], SEGMENT_S[plan[0][0]])
            self.map_pre['survey'] = self.survey('empty')
            self.done(index, **self.map_pre['survey'])
            self.move('back_to_pickup', plan[-1][1], SEGMENT_S['portal_survey'])
        index = self.phase('cycle')
        for role, q in plan[1:9]:
            self.move(role, q, SEGMENT_S[int(role) if role.isdigit() else role],
                      'release' if role == '8' else None)
            if role == '2':
                self.settle_then_attach()
        self.done(index, segments=8)
        index = self.phase('after_release_survey')
        for role, q in plan[9:13]:
            self.move(role, q, SEGMENT_S[int(role) if role.isdigit() else role])
        if self.args.camera_only:
            delta = {k: self.camera_counts[k]-before[k] for k in CAMERA_TOPICS}
            camera_verdict(delta, self.args.camera_min_frames)
            self.done(index, camera_frames=delta)
        else:
            self.move('post_drop_home', plan[-1][1], SEGMENT_S['home'])
            self.move(plan[13][0], plan[13][1], SEGMENT_S[plan[13][0]])
            post = self.survey('after_release')
            require_progress(self.map_pre['survey']['identity'], post['identity'])
            post['validity'] = validity_brief(self.call(self.get_validity,
                                                       self.map_srvs['get_validity'].Request()))
            self.map_post = post
            self.done(index, **post)
        index = self.phase('return_home')
        self.move('home', plan[-1][1], SEGMENT_S['home' if self.args.camera_only else 'portal_after_release'])
        self.done(index)
        tail = self.sim_ns()+500_000_000
        deadline = time.monotonic()+8
        while self.samples[-1]['t'] < tail:
            assert time.monotonic() < deadline
            rclpy.spin_once(self.node, timeout_sec=.05)
        assert [s['held'] for s in self.signals] == [False, True, False], \
                'vacuum feedback sequence %r' % [s['held'] for s in self.signals]
        self.verdict = 'PASS'

    def write_outputs(self, error=None):
        (self.out/'fjt.json').write_text(json.dumps(dict(
            events=self.events, samples=self.samples, receipts=self.receipts_vacuum,
            signals=self.signals)))
        (self.out/'graph.json').write_text(json.dumps(self.graph))
        if not self.args.camera_only:
            (self.out/'receipts.jsonl').write_text(
                ''.join(json.dumps(r)+'\n' for r in self.receipts))
            (self.out/'map.json').write_text(json.dumps(dict(
                pre=self.map_pre, post=self.map_post, receipts=len(self.receipts))))
        if self.camera_counts:
            (self.out/'camera.json').write_text(json.dumps(self.camera_counts))
        manifest = dict(driver='newton_map_probe.py', verdict=self.verdict,
                        variant=self.args.variant, camera_only=self.args.camera_only,
                        release_pin=RELEASE, identity=self.identity,
                        drop_offset_xy=[self.args.drop_offset_x, self.args.drop_offset_y],
                        survey_dwell_s=self.args.survey_dwell_s,
                        phases=self.phases,
                        error=None if error is None else '%s: %s' % error[:2],
                        traceback='' if error is None else ''.join(
                            traceback.format_exception(*error)))
        (self.out/'manifest.json').write_text(json.dumps(manifest, indent=1))
        return manifest


def msg_brief(msg):
    return dict(status=msg.status, input_stamp_ns=msg.input_stamp_ns,
                identity=dict(epoch=msg.identity.epoch, map_revision=msg.identity.map_revision,
                              observed_revision=msg.identity.observed_revision,
                              geometry_hash=msg.identity.geometry_hash))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('out', type=Path, help='fresh output directory for judge evidence')
    parser.add_argument('assets', type=Path, help='Newton asset package root')
    parser.add_argument('--route', type=Path, default=None,
                        help='recorded PR09c route waypoints (legacy: %s)' % ROUTE)
    parser.add_argument('--map-owner', type=Path)
    parser.add_argument('--variant', choices=('A', 'B'), default='A')
    parser.add_argument('--camera-only', action='store_true',
                        help='PR10 motion without map: camera probe then pure route motion')
    parser.add_argument('--drop-offset-x', type=float, default=.08,
                        help='variant B release offset, world x [m]')
    parser.add_argument('--drop-offset-y', type=float, default=0.,
                        help='variant B release offset, world y [m]')
    parser.add_argument('--survey-dwell-s', type=float, default=2.0)
    parser.add_argument('--controller-timeout-s', type=float, default=60.)
    parser.add_argument('--map-timeout-s', type=float, default=20.)
    parser.add_argument('--camera-min-frames', type=int, default=3)
    args = parser.parse_args(argv)
    if not args.camera_only and args.map_owner is None:
        parser.error("--map-owner is required for lidar surveys")
    if args.route is None:
        parser.error("--route is required (recorded waypoint file)")
    require_ros88()
    args.out.mkdir(parents=True, exist_ok=False)
    probe = None
    error = None
    try:
        inputs = load_inputs(args.assets, args.route)
        rclpy.init(args=[])
        node = rclpy.create_node('newton_map_probe')
        probe = Probe(args.out, inputs, args, node)
        probe.run()
    except BaseException as exc:
        error = (type(exc), exc, exc.__traceback__)
        if probe is not None:
            probe.verdict = 'FAIL'
    finally:
        if probe is not None:
            manifest = probe.write_outputs(error)
            print(json.dumps(dict(verdict=manifest['verdict'], out=str(args.out),
                                  phases=[p['phase'] for p in manifest['phases']],
                                  error=manifest['error'])), flush=True)
        elif error is not None:
            unstarted = dict(driver='newton_map_probe.py', verdict='UNSTARTED',
                             variant=args.variant, camera_only=args.camera_only,
                             release_pin=RELEASE, identity=None,
                             drop_offset_xy=[args.drop_offset_x, args.drop_offset_y],
                             survey_dwell_s=args.survey_dwell_s, phases=[],
                             error='%s: %s' % error[:2],
                             traceback=''.join(traceback.format_exception(*error)))
            (args.out/'manifest.json').write_text(json.dumps(unstarted, indent=1))
        try:
            if probe is not None:
                probe.timeline.close()
                probe.node.destroy_node()
                rclpy.shutdown()
        except Exception:
            pass
    if error is not None:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
