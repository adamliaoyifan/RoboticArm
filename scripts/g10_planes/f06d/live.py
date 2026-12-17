"""J optical fixture, real detector and suction services, C session and counting service."""
from collections import deque
import json
import os
from pathlib import Path
from threading import Thread
from time import monotonic, monotonic_ns, sleep
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String

from luggage_msgs.msg import DetectionFrame, SuctionTopDomainV2
from luggage_msgs.srv import PrepareStudy
from luggage_perception.pickup_region import PickupRegion
from luggage_planning.deploy.manual_preview import PreviewPorts
from luggage_planning.deploy.study_evidence import Recapture
from luggage_planning.deploy.study_session import StudySession
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector
from test_joint_operation_endpoints_native import robot_fixture
from test_pickup_prepare_bridge import render_pickup

from arrival import Arrival, stamp_ns
from fixture import click, confirm, observed
from replay import read, verify
from study_capture import require_anchor, require_fresh
from study_frames import FrameStream, join_frame, retain_suction

OUT = Path(os.environ['OUT'])
Q = (0., -1., 2., 0., -1., np.pi)


def emit(**row):
    with (OUT/'arrival.jsonl').open('a') as stream:
        print(json.dumps(dict(row, steady_ns=monotonic_ns())), file=stream)


class Probe:
    rpc = PreviewPorts.rpc
    call = PreviewPorts.call

    def __init__(self, node, detector):
        self.node, self.detector = node, detector
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.clients = {}
        self.domains = deque(maxlen=8)
        node.create_subscription(SuctionTopDomainV2, '/luggage/suction_top_domain_v2',
                                 self.domains.append, qos_profile_sensor_data)
        self.frames = FrameStream(node, PickupRegion((640, 480), (0, 0, 640, 480)), 'bridge_optical', emit)
        model = EndpointModel(*robot_fixture(), position_tolerance_m=.002, orientation_tolerance_rad=.02)
        self.tcp = tuple(map(float, model.urdf.tcp(list(Q), model.path)[:3, 3]))
        self.args = SimpleNamespace(max_age_ms=10000, stationary_window_ms=500, stationary_tolerance_rad=.001)
        self.joints = deque(maxlen=10)
        self.requests = []
        detector.create_service(PrepareStudy, '/g10/study/prepare', self.count)
        self.clock = 12_000_000_000

    def count(self, request, response):
        self.requests.append(request)
        (self.folder/'prepare.cdr').write_bytes(serialize_message(request))
        response.result.diagnostic = 'COUNTED'
        return response

    def now(self):
        return self.clock

    def spin(self):
        self.executor.spin_once(timeout_sec=.02)

    def feed(self, sequence, *, loss=False):
        self.clock += 200_000_000
        now = Time(nanoseconds=self.clock)
        d = self.detector
        d.get_clock().set_ros_time_override(now)
        self.node.get_clock().set_ros_time_override(now)
        fields = render_pickup(self.tcp, now.to_msg())
        yolo, depth = fields['yolo'], fields['depth']
        yolo.instance_id, yolo.generation = self.arrival.instance_id, self.arrival.generation
        yolo.frame_seq = sequence
        self.joints.append(JointState(header=depth.header, name=list(reversed(OPERATION_JOINTS)),
                                      position=list(reversed(Q))))
        if loss:
            yolo.detections = []
        # J supplies segmentation and depth. Give Web an exact-stamp rendering of that mask.
        gray = (np.frombuffer(depth.data, '<u2') // 5).astype('u1')
        rgb = Image(header=depth.header, width=depth.width, height=depth.height,
                    step=depth.width*3, encoding='rgb8', data=np.repeat(gray, 3).tobytes())
        self.frames.rgb.append(rgb)
        self.frames.depth.append(depth)
        self.frames.receive(yolo)
        self.fields = fields
        if loss:
            self.save('loss', {name+'.cdr': serialize_message(msg) for name, msg in fields.items()})
            return
        d._tf_buffer.set_transform(fields['tf'], 'bridge')
        d._on_status(fields['status'])
        d._support_info_cb(fields['info'])
        d._raw_depth_cb(depth)
        d._instance_mask_cb(fields['mask'])
        d._on_filter_stats(String(data=json.dumps(dict(generation=yolo.generation,
                                                      last_cargo_n_points=fields['cloud'].width))))
        d._yolo_cb(yolo)
        d._cloud_cb(fields['cloud'])
        end = monotonic()+5
        while not self.domains or stamp_ns(self.domains[-1]) != self.clock:
            if monotonic() >= end:
                raise TimeoutError('MISSING_RENDERED_DOMAIN')
            self.spin()

    def save(self, stage, files):
        folder = self.folder/stage
        folder.mkdir()
        for name, data in files.items():
            (folder/name).write_bytes(data)

    def measure(self, stage, request_id):
        files = {name+'.cdr': serialize_message(msg) for name, msg in self.fields.items()}
        deadline = monotonic()+20.
        try:
            scan = SimpleNamespace(opened_ns=self.arrival.opened_ns)
            box, domain = PreviewPorts.measured_box(self, scan, deadline, files)
            self.arrival.guard(self, box, domain)
            files['domain.cdr'] = serialize_message(domain)
            binding = retain_suction(self.rpc, request_id, box, domain, deadline, files)
            frame = self.frames.join(box, domain, binding, self.spin, deadline, files)
            self.sample, window = PreviewPorts.measured_joints(self)
            files['joints.json'] = json.dumps(window).encode()
            emit(stage=stage, stamp_ns=stamp_ns(box), instance=domain.instance_id,
                 dimensions=[box.width, box.depth, box.height], digest=domain.domain_sha256)
            return frame
        finally:
            self.save(stage, files)

    def recapture(self, request_id, confirmed, entered):
        emit(stage='confirmed', confirmed=confirmed, entered=entered)
        self.feed(65)
        self.fresh = self.measure('fresh', request_id)
        require_fresh(stamp_ns(self.fresh.box), confirmed, self.now())
        require_anchor(PreviewPorts.measured_joints(self)[1], self.anchor)
        return Recapture(self.fresh.box, self.fresh.domain, self.fresh.suction, *self.sample)

    def submit(self, request):
        emit(stage='submitted', request_id=request.request_id)
        return lambda: self.rpc('/g10/study/prepare', PrepareStudy, request, monotonic()+20.).result

    def run(self, index):
        self.folder = OUT/str(index)
        self.folder.mkdir()
        self.frames.track = None
        self.node.get_clock().set_ros_time_override(Time(nanoseconds=self.clock))
        with Arrival(self.node) as self.arrival:
            end = monotonic()+5.
            while self.detector._box_id != self.arrival.instance_id:
                if monotonic() >= end:
                    raise TimeoutError('CURRENT_BOX_NOT_SEEN')
                self.spin()
            for i in range(5):
                self.feed(i)
            initial = self.measure('initial', f'initial-{index}')
            self.anchor = self.sample
            current = observed()
            e = current.evidence
            e.instance_id, e.generation = initial.domain.instance_id, initial.domain.generation
            e.initial_stamp_ns = stamp_ns(initial.box)
            e.initial_domain_sha256 = initial.domain.domain_sha256
            e.initial_observation_id = initial.suction.observation_id
            e.box_sequence = index
            e.start_state_stamp_ns, e.start_joints = self.anchor[0], list(self.anchor[1])
            owner = StudySession(lambda: None if self.frames.track.failure else current,
                                 self.recapture, self.submit, self.now, timeout_ns=60*10**9)
            view = owner.begin()
            cell = current.measured['3'].index(1)
            selected = owner.select(click(view, cell % 149, cell // 149))
            command = confirm(selected, f'confirm-{index}')
            if index == 3:
                self.feed(5, loss=True)
                assert owner.confirm(command).diagnostic == 'LOST'
                assert len(self.requests) == 2
                emit(stage='refused', reason=self.frames.track.failure)
                return
            started = monotonic()
            for i in range(5, 65):
                self.feed(i)
                sleep(max(0., started+(i-4)*.2-monotonic()))
            emit(stage='wait', elapsed=monotonic()-started)
            result = owner.confirm(command)
            assert result.result.diagnostic == 'COUNTED', result
            assert len(self.requests) == index
            assert verify(self.folder) == self.requests[-1]
            assert owner.confirm(command).diagnostic == 'REPLAY'
            archive = Path.home()/'RoboticArm-origin-master/docs/status/evidence/orin-g10-2012'
            case = ('4a25856c93', '0dc66dcceb')[index-1]
            old = read(archive/case/'frame.cdr', DetectionFrame)
            domain = read(archive/case/'domain.cdr', SuctionTopDomainV2)
            try:
                join_frame(self.fresh.rgb, self.fresh.depth, self.fresh.yolo, self.frames.region,
                           self.frames.frame_id, old.box, domain, self.fresh.suction)
            except ValueError as error:
                assert str(error) == 'SAME_FRAME_EVIDENCE_REQUIRED'
                emit(stage='history_refused', case=case, reason=str(error), stamp_ns=stamp_ns(old))
            else:
                raise AssertionError('historical detection accepted')


def main():
    assert os.environ['ROS_DOMAIN_ID'] == '171' and os.environ['ROS_LOCALHOST_ONLY'] == '1'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'use_semantic:=true',
                     '-p', 'top_surface_mode:=dynamic', '-p', 'publish_suction_top_domain:=true',
                     '-p', 'pickup_policy:=dynamic'])
    detector = LuggageDetector()
    node = rclpy.create_node('study_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(detector)
    worker = Thread(target=executor.spin, daemon=True)
    worker.start()
    probe = Probe(node, detector)
    try:
        for index in (1, 2, 3):
            probe.run(index)
        assert len({r.domain.instance_id for r in probe.requests}) == 2
    except BaseException:
        import traceback
        (OUT/'error.txt').write_text(traceback.format_exc())
        if hasattr(probe, 'fields'):
            probe.save('failure', {k+'.cdr': serialize_message(v) for k, v in probe.fields.items()})
        raise
    finally:
        executor.shutdown()
        worker.join()
        probe.executor.shutdown()
        detector.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
