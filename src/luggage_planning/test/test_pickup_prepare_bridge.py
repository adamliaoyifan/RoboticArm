"""Synthetic optical acquisition through the detector and native read-only RPCs."""

from copy import deepcopy
import json
import os
from pathlib import Path
from queue import Queue
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from test_joint_operation_issuance_native import check, native_stack, prepare_stack

pytestmark = pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
                                reason='explicit native pickup bridge gate')


def render_pickup(tcp_xyz, stamp):
    """Place the top at the robot TCP and project the segmented depth into the optical frame."""
    from geometry_msgs.msg import TransformStamped
    from luggage_msgs.msg import YoloBox, YoloDetections
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header, String
    from luggage_perception.eval.dynamic_suction_renderer import NadirRenderer, box_polygon, pixel_bbox
    from luggage_perception.ros_message_adapters import cloud_msg_from_points, instance_mask_msg_from_array

    x, y, z = tcp_xyz
    header = Header(stamp=stamp, frame_id='bridge_optical')
    transform = TransformStamped(header=Header(stamp=stamp, frame_id='world'),
                                 child_frame_id=header.frame_id)
    t = transform.transform.translation
    t.x, t.y, t.z = x, y, z + .8
    transform.transform.rotation.x, transform.transform.rotation.w = 1., 0.
    camera_pose = np.diag([1., -1., -1., 1.])
    camera_pose[:3, 3] = (t.x, t.y, t.z)
    renderer = NadirRenderer({'optical_to_world': camera_pose})
    top = box_polygon((.32, .26), (x, y), 0.)
    platform = box_polygon((1., 1.), (x, y), 0.)
    depth = renderer.render([(z - .18, platform), (z, top)],
                            noise_sigma_mm=0., missing_frac=0., outlier_frac=0.)
    # The bbox-fill backend includes a ring of measured background around the top.
    bbox = pixel_bbox(renderer, top, z)
    left, upper, right, lower = bbox
    mask = np.zeros_like(depth)
    mask[upper:lower, left:right] = 1
    foreground = (mask > 0) & (depth > 0)
    h, w = depth.shape
    camera = renderer.camera
    fx, fy, cx, cy = (camera[key] for key in ('fx', 'fy', 'cx', 'cy'))
    v, u = np.nonzero(foreground)
    d = depth[foreground] / 1000.
    points = np.column_stack(((u - cx) * d / fx, (v - cy) * d / fy, d))
    return dict(
        tf=transform,
        status=String(data=json.dumps(dict(primary_stamp_sec=stamp.sec, primary_stamp_nanosec=stamp.nanosec,
                                           flags=dict(geometry_ok=True, paired_exact=True)))),
        info=CameraInfo(header=header, width=w, height=h, k=[fx, 0., cx, 0., fy, cy, 0., 0., 1.]),
        depth=Image(header=header, encoding='16UC1', width=w, height=h, step=w*2, data=depth.tobytes()),
        mask=instance_mask_msg_from_array(mask, stamp, header.frame_id),
        yolo=YoloDetections(header=header, instance_id='bridge', generation=3, image_width=w, image_height=h,
                            detections=[YoloBox(confidence=1., bbox=bbox)]),
        cloud=cloud_msg_from_points(points, stamp, header.frame_id, source='measure'))


@pytest.fixture(scope='module')
def pickup_detector(native_stack, request):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from rclpy.time import Time
    from luggage_msgs.msg import DetectionFrame, SuctionTopDomainV2
    from luggage_perception.ros_suction_domain import domain_from_message
    from std_msgs.msg import String
    from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector

    owner = native_stack.node
    directory = native_stack.directory / 'pickup'
    directory.mkdir()
    contact_file = Path('src/luggage_description/config/suction_contact_model.yaml').resolve()
    args = ['--ros-args', '-p', 'use_sim_time:=true', '-p', 'use_semantic:=true',
            '-p', 'top_surface_mode:=dynamic', '-p', 'publish_suction_top_domain:=true',
            '-p', 'pickup_policy:=dynamic', '-p', f'suction_contact_model_config:={contact_file}']
    (directory / 'parameters.json').write_text(json.dumps(args))
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init(args=args, domain_id=owner.context.get_domain_id())
    request.addfinalizer(rclpy.shutdown)
    detector = LuggageDetector()
    executor = SingleThreadedExecutor()
    executor.add_node(detector)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    frames, domains = Queue(), Queue()
    subscription = owner.create_subscription(DetectionFrame, '/luggage/perception/detection_frame',
                                             frames.put, qos_profile_sensor_data)
    domain_sub = owner.create_subscription(SuctionTopDomainV2, '/luggage/suction_top_domain_v2',
                                           domains.put, qos_profile_sensor_data)

    next_frame = {}

    def observe(tcp_xyz, stamp, instance='bridge', generation=3):
        output = directory if generation == 3 else directory / str(generation)
        output.mkdir(exist_ok=True)
        limit = time.monotonic() + 5.
        for sub in (subscription, domain_sub):
            while not owner.count_publishers(sub.topic_name) and time.monotonic() < limit:
                time.sleep(.01)
            assert owner.count_publishers(sub.topic_name), sub.topic_name
        detector._on_current_box(String(data=json.dumps(dict(id=instance, generation=generation))))
        # Build the normal five-sample support history ending at the joint acquisition.
        for i in range(5):
            now = Time(nanoseconds=Time.from_msg(stamp).nanoseconds - (4-i)*100_000_000)
            detector.get_clock().set_ros_time_override(now)
            inputs = render_pickup(tcp_xyz, now.to_msg())
            inputs['yolo'].instance_id = instance
            inputs['yolo'].generation = generation
            if generation >= 11:
                inputs['yolo'].frame_seq = next_frame.get(generation, 0)
                next_frame[generation] = inputs['yolo'].frame_seq + 1
            for name, msg in inputs.items():
                (output / f'{i}_{name}.cdr').write_bytes(serialize_message(msg))
            detector._tf_buffer.set_transform(inputs['tf'], 'bridge')
            detector._on_status(inputs['status'])
            detector._support_info_cb(inputs['info'])
            detector._raw_depth_cb(inputs['depth'])
            detector._instance_mask_cb(inputs['mask'])
            detector._yolo_cb(inputs['yolo'])
            detector._cloud_cb(inputs['cloud'])
            frame = frames.get(timeout=10.)
            (output / f'{i}_frame.cdr').write_bytes(serialize_message(frame))
            domain = domains.get(timeout=10.)
            (output / f'{i}_domain.cdr').write_bytes(serialize_message(domain))
            assert domain.header == frame.header and frame.header.stamp == now.to_msg()
            assert frame.pca_valid, frame.pca_reason
        assert frame.support_valid, frame.support_reason
        assert domain.valid, domain.reason
        return frame, domain_from_message(domain)

    try:
        yield SimpleNamespace(observe=observe, contact_file=contact_file)
    finally:
        owner.destroy_subscription(subscription)
        owner.destroy_subscription(domain_sub)
        executor.shutdown(timeout_sec=3.)
        worker.join(timeout=3.)
        detector.destroy_node()
        assert not worker.is_alive()


@pytest.mark.parametrize('prepare_stack', ['pickup_detector'], indirect=True)
def test_detector_first_candidate_reaches_native_prepare_and_check(prepare_stack):
    from rclpy.serialization import serialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict

    fixture = prepare_stack
    request = deepcopy(fixture.request)
    detection = request.detection
    assert detection.suction_candidates
    first = detection.suction_candidates[0]
    assert first.rank == 1 and first.header == detection.header
    assert first.instance_id == fixture.domain.instance_id == 'bridge'
    assert first.generation == request.generation == 3
    assert first.model_hash == fixture.domain.contact_model_hash
    # Prepare chooses its own directed contact on the retained domain.
    # Send only the detector's original first-ranked sample for this acquisition.
    detection.suction_candidates = [first]
    (fixture.directory / 'prepare_request.cdr').write_bytes(serialize_message(request))
    result = fixture.call(request)
    (fixture.directory / 'prepare_response.cdr').write_bytes(serialize_message(result))
    assert result.success and result.reason == 'PLAN_READY', result.reason + result.trace_json
    plan = result.plan
    assert len(plan.legs) == 6 and len(plan.barriers) == 2 and plan.certificate_id
    assert plan.world_from_pick_box == detection.pose
    assert plan.observation_stamp_valid and plan.robot_state_stamp_valid
    assert plan.observation_stamp_ns == plan.robot_state_stamp_ns == fixture.domain.stamp_ns == 12_000_000_000
    assert plan.observation_id == request.observation_id
    assert plan.contact_model_hash == first.model_hash
    provenance = check(fixture, plan)
    (fixture.directory / 'bridge.json').write_text(json.dumps(dict(
        first=message_to_ordereddict(first),
        pick_box=message_to_ordereddict(plan.world_from_pick_box),
        pick_tool=message_to_ordereddict(plan.world_from_pick_tool),
        prepare=result.reason, plan_digest=plan.plan_digest,
        check=message_to_ordereddict(provenance)), indent=2))
    assert provenance.current and provenance.reason == 'OWNER_ISSUANCE_CURRENT'
    assert provenance.map_source.last_integrated_stamp_ns == plan.observation_stamp_ns
    assert provenance.map_source.bound and provenance.map_source.producer == 'grid_g'
    assert provenance.map_source.epoch == request.expected_map_epoch
    assert provenance.map_source.map_revision == plan.map_revision == request.expected_map_revision
    frozen = provenance.frozen_observation
    assert frozen.request_id == plan.request_id == request.request_id
    assert frozen.box_id == plan.box_id == detection.id
    assert frozen.header == detection.header
    assert frozen.domain_sha256 == fixture.domain.digest()
    assert frozen.observation_id == plan.observation_id
    assert frozen.generation == plan.generation == first.generation
    assert frozen.contact_model_hash == first.model_hash
