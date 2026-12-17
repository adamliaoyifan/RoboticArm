"""One local operator session. Only its acquisition executor may spin these ports."""
from contextlib import ExitStack
from hashlib import sha256
from math import isfinite
from pathlib import Path
from threading import Lock
from time import monotonic, monotonic_ns
from uuid import uuid4

from luggage_description.pickup_profile import resolve_pickup_profile
from luggage_description.sensor_extrinsics import CAMERA
from luggage_description.suction_contact_model import contact_policy_hash
from luggage_mapping.placement_surface import derive_placement_surface
from luggage_mapping.prescan import load_bundle
from luggage_mapping.source import same_planning_source_identity
from luggage_msgs.msg import StudyEvidence
from luggage_perception.pickup_region import PickupRegion
from luggage_planning.deploy.manual_handoff import encode
from luggage_planning.deploy.manual_preview import PreviewPorts
from luggage_planning.deploy.study_evidence import ObservedBox, Recapture
from luggage_planning.deploy.study_session import StudySession
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.placement_prior.plane_study import select_plane
from luggage_planning.placement_prior.snapshot import proposal_scene_hash
from rclpy.serialization import serialize_message

from arrival import Arrival, PickupIdentity, stamp_ns
from manual_handoff import Session
from operator_session import bind_prescan, observation_anchor
from static_preview import admit_static
from study_frames import DEPTH, RGB, YOLO, FrameStream, retain_suction

CONFIG = Path(__file__).resolve().parents[2] / 'config'
DOMAIN = '/luggage/suction_top_domain_v2'


def unique_sources(node):
    sources = {}
    for topic in (RGB, DEPTH, YOLO, DOMAIN, PickupIdentity.topic, '/joint_states'):
        endpoints = node.get_publishers_info_by_topic(topic)
        if len(endpoints) != 1 or not any(endpoints[0].endpoint_gid):
            raise ValueError('UNIQUE_PUBLISHER_REQUIRED:' + topic)
        source = endpoints[0]
        sources[topic] = (source.node_name, bytes(source.endpoint_gid).hex())
    return sources


def fixed_profile(ports):
    args = ports.args
    if (args.stationary_window_ms, args.stationary_tolerance_rad, args.max_age_ms,
            args.service_timeout_s, args.prepare_budget_s) != (500, .001, 10000, 20, 30):
        raise ValueError('G10_CAPTURE_LIMITS_REQUIRED')
    pickup = ports.launch.get('pickup_profile', {})
    if pickup.get('scene') != 'g10' or not ports.pickup.profile or not ports.pickup.contact_hash:
        raise ValueError('G10_PROFILE_DIGEST_REQUIRED')
    return resolve_pickup_profile(scene='g10', suction_file=CONFIG/'g10_suction.yaml',
        camera_file=CONFIG/'g10_camera_preview.yaml', camera_sha256=ports.pickup.profile,
        expected_contact_hash=ports.pickup.contact_hash)


def observed_box(snapshot, surface, frame, baseline, anchor, transform, *, operator_id,
                 box_sequence, target_label, model_sha256, scene_sha256, stream):
    source, volume = snapshot.source, snapshot.volume
    evidence = StudyEvidence(operator_id=operator_id, box_sequence=box_sequence, target_label=target_label,
        instance_id=frame.domain.instance_id, generation=frame.domain.generation,
        source_sha256=baseline['checkpoint_sha256'], source_revision=baseline['identity']['map_revision'],
        restored_owner=source.producer, restored_epoch=source.epoch, restored_revision=source.map_revision,
        restored_sha256=source.content_sha256, live_stream=stream, scene_sha256=scene_sha256,
        calibration_sha256=baseline['calibration_sha256'], model_sha256=model_sha256,
        config_sha256=source.config_digest, initial_observation_id=frame.suction.observation_id,
        initial_domain_sha256=frame.domain.domain_sha256, initial_stamp_ns=stamp_ns(frame.box),
        start_state_stamp_ns=anchor[0], start_joints=list(anchor[1]))
    grid = evidence.grid
    grid.frame_id, grid.geometry_hash = 'container_link', source.geometry_hash
    grid.shape, grid.resolution = list(volume.dimensions_xyz), volume.resolution_m
    grid.origin.x, grid.origin.y, grid.origin.z = volume.origin_container
    pose = evidence.world_from_container
    pose.translation.x, pose.translation.y, pose.translation.z = transform[0]
    pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w = transform[1]
    masks = {str(select_plane(surface, plane.plane_id).plane_id): plane.mask.tobytes()
             for plane in surface.planes}
    return ObservedBox(evidence, masks)


def require_anchor(samples, anchor):
    if any(abs(a-b) > .001 for _, joints in samples for a, b in zip(anchor[1], joints)):
        raise ValueError('OBSERVATION_POSE_CHANGED')


def require_fresh(stamp, after_ns, now_ns):
    if stamp <= after_ns or not 0 <= now_ns-stamp <= 10_000_000_000:
        raise ValueError('STALE_CAPTURE')


class StudyCapture:
    """The caller owns the node, the service executor and the PrepareStudy client.

    Run spin_once on the acquisition thread while Web Lite is active. StudySession
    calls _recapture on a separate service thread and waits outside its lock.
    """

    def __init__(self, node, executor, args, prescan, submit, *, box_sequence=1, target_label='P3'):
        self.ports = ports = PreviewPorts(node, executor, args)
        ports.previous = None
        ports.pickup = PickupIdentity(node, ports.launch)
        self.profile = fixed_profile(ports)
        self.region = PickupRegion.load(CONFIG/'g10_pickup.yaml')
        self.stream = FrameStream(node, self.region, CAMERA, self._emit)
        self.args, self.prescan = args, prescan
        self.box_sequence, self.target_label = box_sequence, target_label
        self.initial = self.fresh = self.captured = self.surface = self._current = None
        self.diagnostic = ''
        self._executor = Lock()
        self._arrival = ExitStack()
        self._submit = submit
        self.session = StudySession(self._read, self._recapture, self._dispatch, ports.now,
                                    timeout_ns=300 * 10**9)

    def __enter__(self):
        args, ports = self.args, self.ports
        args.out.mkdir(parents=True, exist_ok=True)
        self._trace = args.out/'arrival.jsonl'
        self._trace.touch(exist_ok=False)
        self._manual = Session(ports, args)
        self.scan = self._manual.scan
        self.baseline = load_bundle(self.prescan, ports.launch['scene_config'], ports.launch['model_sha256'])
        self.interval = bind_prescan(self.prescan, self._manual, baseline=self.baseline)
        deadline = monotonic()+args.service_timeout_s
        while monotonic() < deadline:
            self._spin()
            try:
                self.anchor = observation_anchor(ports)
                self.sources = unique_sources(ports.node)
                break
            except ValueError:
                if monotonic() >= deadline:
                    raise
        else:
            raise TimeoutError('STUDY_SOURCES_UNAVAILABLE')
        self.transform = self._configuration(deadline)
        from rcl_interfaces.msg import ParameterEvent
        from rclpy.qos import qos_profile_parameter_events
        self._changes = ports.node.create_subscription(
            ParameterEvent, '/parameter_events', self._configuration_event, qos_profile_parameter_events)
        self._emit(stage='startup', anchor=self.anchor, sources=self.sources,
                   roi=self.region.bbox, transform=self.transform, profile=self.profile.camera_sha256)
        return self

    def __exit__(self, *exc):
        self.session.invalidate()
        with self._executor:
            self._arrival.close()
            self.ports.node.destroy_subscription(self._changes)

    def _configuration_event(self, event):
        if self._current is None or event.node not in ('/joint_operation_prepare', '/plane_study'):
            return
        watched = {'robot_description', 'robot_description_semantic', 'scene_tf_config',
                   'frame_scene_revision', 'container_translation', 'container_quaternion_xyzw'}
        if any(p.name in watched for group in (event.new_parameters, event.changed_parameters,
                                               event.deleted_parameters) for p in group):
            self._current = None
            self.diagnostic = 'MODEL_OR_SCENE_CHANGED'
            self.session.invalidate()

    @property
    def challenge(self):
        return self._manual.challenge

    def _configuration(self, deadline):
        ports = self.ports
        roi, = ports.parameters('/semantic_segmenter', ['pickup_region_file'], deadline)
        detector = ports.parameters('/luggage_detector',
            ['pickup_policy', 'pickup_contact_hash', 'preview_profile_sha256'], deadline)
        plan = ports.parameters('/joint_operation_prepare',
            ['pickup_policy', 'pickup_contact_hash', 'container_translation', 'container_quaternion_xyzw'],
            deadline)
        identity = ['g10', self.profile.model.identity_hash]
        if (not roi or PickupRegion.load(roi) != self.region or detector != identity+[self.profile.camera_sha256]
                or plan[:2] != identity):
            raise ValueError('PICKUP_CONFIGURATION_CHANGED')
        return plan[2:]

    def _emit(self, **row):
        with self._trace.open('ab') as stream:
            stream.write(encode(dict(row, steady_ns=monotonic_ns(), ros_ns=self.ports.now()))+b'\n')

    def _spin(self):
        self.ports.executor.spin_once(timeout_sec=.02)

    def _read(self):
        if self.stream.track and self.stream.track.failure:
            self.diagnostic = self.stream.track.failure
            return None
        return self._current

    def _guard(self):
        ports = self.ports
        ports.arrival.require_owner()
        if self.stream.track and self.stream.track.failure:
            raise ValueError(self.stream.track.failure)
        if unique_sources(ports.node) != self.sources:
            raise ValueError('PUBLISHER_CHANGED')
        now = ports.now()
        if now < self._last_clock:
            raise ValueError('CLOCK_ROLLBACK')
        self._last_clock = now
        if ports.receipts:
            latest = ports.receipts[-1].identity
            source = self.captured.source
            if (str(latest.epoch), latest.map_revision, latest.config_digest, latest.geometry_hash) != (
                    source.epoch, source.map_revision, source.config_digest, source.geometry_hash):
                raise ValueError('MAP_CHANGED')

    def _observe_joints(self):
        # Keep monitoring during long solves. A return to the anchor cannot re-arm a session.
        for message in reversed(self.ports.joints):
            if stamp_ns(message) <= self._joint_stamp:
                break
            positions = dict(zip(message.name, message.position))
            if (len(positions) != len(message.name) or len(message.name) != len(message.position)
                    or any(not isfinite(positions.get(name, float('nan'))) for name in OPERATION_JOINTS)):
                raise ValueError('INVALID_JOINT_SAMPLE')
            if any(abs(positions[name]-start) > .001 for name, start in zip(OPERATION_JOINTS, self.anchor[1])):
                self.session.revoke_planning()
                self.diagnostic = 'OBSERVATION_POSE_CHANGED'
                break
        if self.ports.joints:
            self._joint_stamp = stamp_ns(self.ports.joints[-1])

    def spin_once(self):
        with self._executor:
            self._spin()
            if self._current:
                try:
                    self._guard()
                    self.stream.track.require_recent(self.ports.now())
                    self._observe_joints()
                except ValueError as error:
                    self._fail(error)

    def _fail(self, error):
        self._current = None
        self.diagnostic = str(error)
        self._emit(stage='refused', reason=self.diagnostic)
        self._arrival.close()
        self.session.invalidate()

    def begin(self, control):
        """A new load always opens a new arrival and revokes the previous confirmation."""
        with self._executor:
            self.session.invalidate()
            self._arrival.close()
            self.stream.track = self.initial = self.fresh = self.captured = self.surface = self._current = None
            self._joint_stamp = self.anchor[0]
            self.diagnostic = ''
            ports = self.ports
            files = {}
            self.folder = self.args.out/uuid4().hex
            self.folder.mkdir()
            try:
                if control.get('challenge_id') != self.challenge or control.get('static_confirmed') is not True:
                    raise ValueError('STATIC_CONFIRMATION_REQUIRED')
                self._last_clock = ports.now()
                ports.arrival = self._arrival.enter_context(Arrival(ports.node))
                self._emit(stage='arrival', directory=self.folder.name, instance_id=ports.arrival.instance_id,
                           generation=ports.arrival.generation, box_sequence=self.box_sequence)
                self.scan.rescan(ports.now(), self.scan.baseline_observed_revision)
                deadline = monotonic() + self.args.service_timeout_s + self.interval
                while not any(r.status == 'INTEGRATED' and r.accepted_points
                              and r.input_stamp_ns > self.scan.opened_ns for r in ports.receipts):
                    if monotonic() >= deadline:
                        raise TimeoutError('FRESH_MANUAL_INTEGRATION_REQUIRED')
                    self._spin()
                request, self.captured = admit_static(self._manual, self.baseline, control, files)
                self.surface = derive_placement_surface(self.captured, expected_source=self.captured.source)
                deadline = monotonic()+self.args.service_timeout_s
                scene = ports.scene(deadline)
                files['scene.cdr'] = serialize_message(scene)
                self._scene = proposal_scene_hash(scene)
                self.initial, _ = self._measure(request, self.scan.opened_ns, deadline, 'initial')
                self._current = observed_box(self.captured, self.surface, self.initial, self.baseline,
                    self.anchor, self.transform, operator_id=self.args.operator_id, box_sequence=self.box_sequence,
                    target_label=self.target_label, model_sha256=ports.launch['model_sha256'],
                    scene_sha256=self._scene, stream=self.sources[RGB][1])
                view = self.session.begin()
                self._selectable = monotonic_ns()
                return view
            except Exception as error:
                self._fail(error)
                return self.session.read()
            finally:
                for name, data in files.items():
                    (self.folder/name).write_bytes(data)

    def _measure(self, request, after, deadline, stage):
        ports = self.ports
        files = {}
        folder = self.folder/stage
        folder.mkdir(parents=True)
        try:
            self._guard()
            if self._configuration(deadline) != self.transform:
                raise ValueError('TRANSFORM_CHANGED')
            ports.arrival.wait(ports, deadline, after_ns=after)
            box, domain = ports.measured_box(self.scan, deadline, files)
            files['domain.cdr'] = serialize_message(domain)
            ports.arrival.guard(ports, box, domain)
            require_fresh(stamp_ns(box), after, ports.now())
            measurement = ports.pickup.bind(ports, domain, deadline, files)
            if self.initial and measurement != dict(self._identity, pickup_stamp_ns=stamp_ns(domain)):
                raise ValueError('PICKUP_IDENTITY_CHANGED')
            self._identity = measurement
            suction = retain_suction(ports.rpc, request, box, domain, deadline, files,
                                      policy_sha256=contact_policy_hash(self.profile.model))
            frame = self.stream.join(box, domain, suction, self._spin, deadline, files)
            while not ports.joints or stamp_ns(ports.joints[-1]) <= after:
                if monotonic() >= deadline:
                    raise TimeoutError('FRESH_JOINTS_REQUIRED')
                self._spin()
            sample, samples = ports.measured_joints()
            files['joints.json'] = encode(samples)
            require_anchor(samples, self.anchor)
            self._guard()
            require_fresh(stamp_ns(box), after, ports.now())
            self._emit(stage=stage, stamp_ns=stamp_ns(box), domain=domain.domain_sha256,
                       dimensions=[box.width, box.depth, box.height], joint_stamp_ns=sample[0],
                       valid_depth_fraction=frame.valid_depth_fraction)
            return frame, sample
        finally:
            for name, data in files.items():
                (folder/name).write_bytes(data)

    def _request_folder(self, session_id, request_id):
        key = sha256((session_id + '/' + request_id).encode()).hexdigest()
        return self.folder/'requests'/key

    def _recapture(self, request_id, confirmed, entered):
        with self._executor:
            deadline = entered/1e9+self.args.service_timeout_s
            self._emit(stage='confirmed', request_id=request_id, confirmed_ns=confirmed,
                       entered_ns=entered, operator_wait_ns=entered-self._selectable)
            try:
                ports = self.ports
                if ports.now() < max(confirmed, self._last_clock):
                    raise ValueError('CLOCK_ROLLBACK')
                if self._current is None:
                    raise ValueError('INVALIDATED')
                view = self.session.read()
                if not view.session_id:
                    raise ValueError('INVALIDATED')
                stage = 'fresh'
                if (self.folder/'fresh').exists():
                    folder = self._request_folder(view.session_id, request_id)
                    stage = str(folder.relative_to(self.folder)/'fresh')
                fresh, sample = self._measure(request_id, confirmed, deadline, stage)
                owner, calibration, validity = ports.identity(deadline)
                latest = ports.capture(self.scan, request_id, deadline)
                if (owner != self.scan.owner_id or calibration != self.scan.calibration_sha256
                        or validity.state != 'VALID' or validity.generation != latest.source.validity_generation
                        or not same_planning_source_identity(self.captured.source, latest.source)
                        or proposal_scene_hash(ports.scene(deadline)) != self._scene):
                    raise ValueError('MAP_OR_SCENE_CHANGED')
                self._guard()
                self.stream.track.require_recent(ports.now())
                self._observe_joints()
                require_fresh(stamp_ns(fresh.box), confirmed, ports.now())
                require_fresh(sample[0], confirmed, ports.now())
                if monotonic() >= deadline:
                    raise TimeoutError('RECAPTURE_TIMEOUT')
                if view.state == 'RECAPTURING':
                    self.fresh = fresh
                return Recapture(fresh.box, fresh.domain, fresh.suction, *sample)
            except Exception as error:
                if str(error) == 'OBSERVATION_POSE_CHANGED':
                    self.session.revoke_planning()
                else:
                    self._fail(error)
                raise

    def _dispatch(self, request):
        folder = self.folder
        if (folder/'prepare.cdr').exists():
            folder = self._request_folder(request.session_id, request.request_id)
        with (folder/'prepare.cdr').open('xb') as stream:
            stream.write(serialize_message(request))
        self._emit(stage='submitted', request_id=request.request_id)
        return self._submit(request)
