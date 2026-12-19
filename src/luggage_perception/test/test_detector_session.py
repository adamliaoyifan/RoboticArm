"""Two arrivals through actual local and ROS subscriptions, no external camera."""

from copy import deepcopy
import json
import os
from pathlib import Path
from threading import Event, Timer
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header, String

from luggage_description.sensor_extrinsics import CAMERA
from luggage_msgs.msg import YoloBox, YoloDetections
from luggage_perception import ros_message_adapters as adapters
from luggage_perception.local_pickup import LocalPickup, pickup_outputs
from luggage_perception.pickup_window import Request
from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector


ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'deployment_ws/config'
PROFILE = CONFIG / 'g10_camera_preview.yaml'
TOPICS = {
    'depth': (Image, '/luggage/preprocessed/camera/depth/image'),
    'info': (CameraInfo, '/luggage/preprocessed/camera/depth/camera_info'),
    'rgb': (Image, '/luggage/preprocessed/camera/color/image'),
    'mask': (Image, '/luggage/semantic/instance_mask'),
    'labels': (Image, '/luggage/semantic/mask'),
    'yolo': (YoloDetections, '/luggage/semantic/yolo_detections'),
    'cloud': (PointCloud2, '/luggage/semantic/cargo_points'),
}


def transform(node, child, pose):
    msg = TransformStamped(header=Header(frame_id='world'), child_frame_id=child)
    t, q = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = pose[:3, 3].tolist()
    q.x, q.y, q.z, q.w = Rotation.from_matrix(pose[:3, :3]).as_quat().tolist()
    node._tf_buffer.set_transform_static(msg, 'synthetic')


def scene(node, number, stamp, *, small=False, conflict=False):
    """An overhead camera, 200 mm step and a measured outer support ring."""
    k = node._preview.profile.intrinsics
    header = Header(stamp=stamp, frame_id=CAMERA)
    half = 33 if small else 64
    bbox = [312-half, 118, 328+half, 242]
    depth = np.full((360, 640), 955 if conflict else 1000, dtype=np.uint16)
    depth[126:234, 320-half:320+half] = 800
    mask = np.zeros_like(depth)
    mask[118:242, 312-half:328+half] = 1
    v, u = np.nonzero(depth == 800)
    xyz = np.column_stack(((u-k[2])*.8/k[0], (v-k[5])*.8/k[4], np.full(len(v), .8)))
    return dict(
        info=CameraInfo(header=header, width=640, height=360, k=list(k)),
        depth=Image(header=header, width=640, height=360, step=1280,
                    encoding='16UC1', data=depth.tobytes()),
        mask=adapters.instance_mask_msg_from_array(mask, stamp, CAMERA),
        labels=adapters.mask_msg_from_array(mask.astype('uint8')*2, stamp, CAMERA),
        yolo=YoloDetections(header=header, instance_id=str(number), generation=number,
                            image_width=640, image_height=360,
                            detections=[YoloBox(label=2, confidence=1., bbox=bbox)]),
        cloud=adapters.cloud_msg_from_points(xyz, stamp, CAMERA, source='measure'))


@pytest.mark.parametrize('mode', ['continuous', 'request', 'event'])
@pytest.mark.parametrize('asynchronous', [False, True])
@pytest.mark.parametrize('local', [True, False])
def test_detector_lifecycle(mode, asynchronous, local, monkeypatch):
    run_lifecycle(mode, asynchronous, local, monkeypatch)


@pytest.mark.parametrize("asynchronous", [False, True])
def test_cross_camera(asynchronous, monkeypatch):
    run_lifecycle('continuous', asynchronous, True, monkeypatch, cross_camera=True)


def run_lifecycle(mode, asynchronous, local, monkeypatch, *, cross_camera=False):
    params = dict(use_semantic='true', top_surface_mode='dynamic', pickup_policy='g10',
                  publish_box_top='true', publish_plane_trace='true', publish_suction_top_domain='true',
                  preview_profile_file=PROFILE, preview_profile_sha256=json.loads(
                      PROFILE.read_text())['profile_sha256'],
                  preview_suction_file=CONFIG / 'g10_suction.yaml',
                  preview_uld_size_xy='[1.57, 2.07]',
                  suction_contact_model_config=ROOT / 'src/luggage_description/config/suction_contact_model.yaml',
                  async_suction=str(asynchronous).lower(), pickup_mode=mode, estimate_retry_count=0,
                  cloud_max_age_sec='8.0')
    args = ['--ros-args']
    for key, value in params.items():
        args.extend(['-p', f'{key}:={value}'])
    rclpy.init(args=args)
    source = Node('session_camera')
    link = LocalPickup() if local else None
    publish = pickup_outputs(source, link)
    writers = {key: publish(kind, topic, 10) for key, (kind, topic) in TOPICS.items()}
    node = None
    release = Event()
    log = os.environ.get('DETECTOR_SESSION_EVIDENCE')
    if log:
        if cross_camera:
            log = Path(log) / 'cross-camera'
        log = Path(log) / f'{mode}-{asynchronous}-{local}'
        log.mkdir(parents=True)
        (log/'args.json').write_text(json.dumps(args))

    try:
        node = LuggageDetector(local=link)
        assert (node._workers.suction is not None) == asynchronous
        observations = node._observations
        overhead = np.diag([1., -1., -1., 1.])
        overhead[2, 3] = 1.
        transform(node, CAMERA, overhead @ np.linalg.inv(node._preview.delta))
        transform(node, 'elfin_base_link', np.eye(4))
        container = np.eye(4)
        container[0, 3] = -5.
        transform(node, 'container_link', container)
        errors, frames = [], []
        node._workers._error = errors.append
        finish = node._workers._finish
        done, blocked = Event(), Event()

        def consume(inputs, prepared):
            try:
                finish(inputs, prepared)
            except Exception as error:
                errors.append(error)
            finally:
                done.set()

        def capture(message):
            frames.append(message)
            if log:
                (log/f'{message.generation}-frame.cdr').write_bytes(serialize_message(message))

        node._workers._finish = consume
        monkeypatch.setattr(node._frame_pub, 'publish', capture)
        if cross_camera:
            tops = []
            monkeypatch.setattr(node._top_pub, 'publish', tops.append)
        original = node._suction_evaluator.update

        def delay(*args, **kwargs):
            original(*args, **kwargs)
            if kwargs['generation'] in (5, 7, 10, 11):
                blocked.set()
                assert release.wait(5)

        monkeypatch.setattr(node._suction_evaluator, 'update', delay)

        def until(condition):
            deadline = time.monotonic() + 5.
            while not condition():
                assert not errors, errors
                assert time.monotonic() < deadline, (frames[-1:] and frames[-1].pca_reason, errors)
                rclpy.spin_once(node, timeout_sec=.01)
            assert not errors, errors

        until(lambda: all(writer.get_subscription_count() for writer in writers.values()))

        def change(n):
            node._on_current_box(String(data=json.dumps(dict(id=str(n), generation=n))))
            node._on_filter_stats(String(data=json.dumps(dict(generation=n, n_points=100))))
            assert not node._frame_window.latest_ns()
            assert node._current_directed_suction_context() is None

        def submit(n, *, missing=False, same_box=None, **options):
            done.clear()
            blocked.clear()
            release.clear()
            if same_box is None:
                change(n)
            box = n if same_box is None else same_box
            future = None
            if observations:
                future = observations._begin(Request('read'+str(n), str(box), box, 0, 15.), None)
            stamp = node.get_clock().now().to_msg()
            inputs = scene(node, box, stamp, **options)
            if cross_camera and n == 2:
                inputs['yolo'].header = deepcopy(inputs['yolo'].header)
                inputs['yolo'].header.frame_id = 'second_camera'
            if missing:
                inputs.pop('mask')
            node._on_status(String(data=json.dumps(dict(
                primary_stamp_sec=stamp.sec, primary_stamp_nanosec=stamp.nanosec,
                flags=dict(geometry_ok=True, paired_exact=True)))))
            for name, msg in inputs.items():
                if log:
                    (log/f'{n}-{name}.cdr').write_bytes(serialize_message(msg))
                if name == 'yolo':
                    def ready():
                        snapshot = node._snapshot(msg, inputs['cloud'])
                        return (snapshot.depth and snapshot.labels and snapshot.intrinsics
                                and (missing or snapshot.mask))
                    until(ready)
                writers[name].publish(msg)
            until((blocked if n in (5, 7, 10, 11) else done).is_set)
            return future

        for n in range(1, 5):
            future = submit(n, small=n == 3)
            frame = frames[-1]
            assert frame.generation == n and frame.instance_id == str(n)
            if cross_camera and n == 2:
                assert len(tops) == 2 and tops[0].valid and not tops[1].valid
                assert tops[1].reason == frame.pca_reason == 'DETECT_ACQUISITION_MISMATCH'
                assert not frame.pca_valid and not frame.box.suction_candidates
                assert node._current_directed_suction_context() is None
                return
            assert frame.pca_valid and frame.support_valid, (frame.pca_reason, frame.support_reason)
            assert bool(frame.box.suction_candidates) == (n != 3)
            if observations:
                assert future.done() == (n != 3)
                if n != 3:
                    assert future.result().success
            else:
                assert node.handle_detect(None, None).success == (n != 3)
            reads = list(node._auth_reads)
            for _ in range(3):
                node._publish_diagnostics('debug', False, .1, 'probe')
            assert node._auth_reads == reads and node._workers.thread.is_alive()
        assert node._preview.floor.issue_count == 1

        def replay(n):
            duplicate = observations._begin(Request('read'+str(n), str(n), n, 0, 15.), None)
            assert duplicate.done()
            return duplicate.result()

        if observations:
            assert replay(4).success
            info = scene(node, 4, node.get_clock().now().to_msg())['info']
            info.k[0] += 1.
            node._support_info_cb(info)
            stale_calibration = replay(4)
            info.k[0] -= 1.
            node._support_info_cb(info)

        submit(5)
        change(6)
        release.set()
        until(done.is_set)
        assert len(frames) == 4
        submit(6, missing=True)
        assert frames[-1].generation == 6 and not frames[-1].pca_valid
        assert not frames[-1].box.suction_candidates

        submit(7)
        old_epoch = node._camera.epoch
        rolled = Image(header=Header(frame_id=CAMERA))
        node._raw_depth_cb(rolled)
        assert node._camera.epoch > old_epoch and node._preview.floor.reference is None
        release.set()
        until(done.is_set)
        assert len(frames) == 5

        submit(11)
        # Expire an in-flight job without sleeping through the configured age.
        with monkeypatch.context() as patch:
            patch.setattr(node, '_stamp_age_sec', lambda stamp: 9.)
            release.set()
            until(done.is_set)
        assert len(frames) == 5
        submit(8)
        assert frames[-1].generation == 8 and frames[-1].support_valid
        if observations:
            assert replay(8).success
        conflict = submit(9, same_box=8, conflict=True)
        if observations:
            assert conflict.done() and conflict.result().reason == "PICKUP_FLOOR_CONFLICT"
            stale_floor = replay(8)
            assert [reply.reason for reply in (stale_calibration, stale_floor)] == ['EXPIRED'] * 2
            assert not any(reply.success or reply.luggage for reply in (stale_calibration, stale_floor))
        assert node._preview.invalid and node._preview.floor.reference is None
        assert len(frames) == 6 and not node._frame_window.latest_ns()
        assert node._current_directed_suction_context() is None
        # Restart after the conflict. Close with an evaluation and a ROS
        # observation still outstanding. Releasing it cannot publish the frame.
        node.destroy_node()
        node = None
        if local:
            link = LocalPickup()
            publish = pickup_outputs(source, link)
            writers = {key: publish(kind, topic, 10) for key, (kind, topic) in TOPICS.items()}
        node = LuggageDetector(local=link)
        observations = node._observations
        transform(node, CAMERA, overhead @ np.linalg.inv(node._preview.delta))
        transform(node, 'elfin_base_link', np.eye(4))
        transform(node, 'container_link', container)
        monkeypatch.setattr(node._frame_pub, 'publish', capture)
        original = node._suction_evaluator.update
        monkeypatch.setattr(node._suction_evaluator, 'update', delay)
        until(lambda: all(writer.get_subscription_count() for writer in writers.values()))
        pending = submit(10)
        workers = node._workers
        timer = Timer(.05, release.set)
        timer.start()
        started = time.monotonic()
        node.destroy_node()
        elapsed = time.monotonic() - started
        node = None
        timer.join()
        assert elapsed < 2. and not workers.thread.is_alive()
        assert not workers.suction or not workers.suction._thread.is_alive()
        assert len(frames) == 6
        if observations:
            assert pending.done() and pending.result().reason == 'SHUTDOWN'
        if log:
            (log/'summary.json').write_text(json.dumps(dict(
                shutdown_sec=elapsed, generations=[f.generation for f in frames],
                reasons=[f.pca_reason for f in frames],
                candidates=[len(f.box.suction_candidates) for f in frames])))
    finally:
        release.set()
        if node is not None:
            node.destroy_node()
        source.destroy_node()
        rclpy.shutdown()



def test_partial_acquisition_expires_without_neighbor_mask_and_cannot_be_repaired():
    from luggage_perception.detector_acquisition import AcquisitionBuffer
    buffer = AcquisitionBuffer(2, 2, 1., need_mask=True, need_labels=True)
    key = 1, 12
    pair = YoloDetections(), PointCloud2()
    buffer.add_image(key, Image())
    assert buffer.park(key, pair) is None
    buffer.add_image((1, 13), Image(), instance=True)
    buffer.add_labels(key, Image())
    assert buffer.ready() is None
    buffer.wait_sec = 0.
    assert buffer.ready() == pair
    frozen = buffer.snapshot(key, *pair, 0, 0, 'config')
    buffer.add_image(key, Image(), instance=True)
    assert frozen.mask is None
    assert buffer.snapshot(key, *pair, 0, 0, 'config').mask is not None
