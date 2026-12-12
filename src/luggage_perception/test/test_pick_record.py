from pathlib import Path

import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from luggage_msgs.msg import (
    DetectionFrame, SuctionCandidate, SuctionTopDomainV2, YoloDetections)
from luggage_perception.pickup_evidence_store import lookup
from luggage_perception.pickup_window import Request
from luggage_perception.ros_pickup_observation import PickupObservationServer


@pytest.fixture
def server(tmp_path):
    rclpy.init(args=['--ros-args', '-p', 'pickup_evidence_dir:=' + str(tmp_path)])
    node = rclpy.create_node('test_pick_record')
    observations = PickupObservationServer(
        node, ReentrantCallbackGroup(), lambda: ('box', 7, 3), event_driven=True)
    try:
        yield observations
    finally:
        observations.destroy()
        node.destroy_node()
        rclpy.shutdown()


def observe(server, stale=False):
    request = Request('pick-1', 'box', 7, 0, 5.)
    future = server._begin(request, None)
    stamp = server.windows.active.lower_ns + 1
    frame = DetectionFrame(instance_id='box', generation=7)
    frame.header.frame_id = 'world'
    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(stamp, 10**9)
    frame.box.header = frame.header
    frame.box.top_surface_valid = True
    for rank in (1, 2):
        candidate = SuctionCandidate(header=frame.header, instance_id='box', rank=rank,
                                     generation=6 if stale else 7, candidate_id=f'C{rank}')
        candidate.contact_pose.position.x = 0.25 * rank
        frame.box.suction_candidates.append(candidate)
    domain = SuctionTopDomainV2(header=frame.header, instance_id='box', generation=7,
                                valid=True, domain_sha256='a' * 64)
    inputs = dict(rgb=Image(), depth=Image(), rgb_info=CameraInfo(), depth_info=CameraInfo(),
                  mask=Image(), instance_mask=Image(), cloud=PointCloud2(),
                  detections=YoloDetections(instance_id='box', generation=7))
    for topic, msg in inputs.items():
        msg.header.stamp = frame.header.stamp
        server.evidence.note(topic, msg)
    server.observe(frame, lambda item: None, domain=domain)
    result = future.result()
    assert result.success and server._begin(request, None).result() == result
    assert server.evidence.flush() and not server.evidence.errors
    return result, inputs, domain


def test_exact_record_tracks_the_answer_even_without_a_bag(tmp_path, server):
    result, inputs, domain = observe(server)
    manifest = lookup(tmp_path, result.request_id, observation_id=result.observation_id)
    assert manifest['status'] == 'saved'
    assert manifest['camera_epoch'] == 3
    assert manifest['pick']['frame_id'] == 'world'
    assert [p['rank'] for p in manifest['pick']['candidates']] == [1, 2]
    assert manifest['pick']['candidates'][1]['contact_pose']['position']['x'] == .5
    expected = dict(inputs, pick=result.luggage[0], top_domain=domain)
    assert len(manifest['records']) == len(expected)
    for row in manifest['records']:
        raw = (Path(manifest['directory']) / row['file']).read_bytes()
        original = expected[row['topic']]
        assert deserialize_message(raw, type(original)) == original
    assert len(list(tmp_path.glob('*/manifest.json'))) == 1


def test_stale_candidate_cannot_make_a_complete_record(tmp_path, server):
    result, _, _ = observe(server, stale=True)
    manifest = lookup(tmp_path, result.request_id)
    assert manifest['status'] == 'incomplete'
    assert manifest['missing']['pick'] == 'candidate_identity_mismatch'
    assert 'pick' not in manifest


def test_failed_request_does_not_inherit_previous_pick(tmp_path, server):
    observe(server)
    capture = server.evidence
    assert capture.begin('missing-depth')
    capture.end('missing-depth', success=False, reason='DETECT_NO_CLOUD')
    capture.close()
    assert capture.flush()
    manifest = lookup(tmp_path, 'missing-depth')
    assert not manifest['success'] and 'pick' not in manifest
    assert all(row['topic'] not in ('pick', 'top_domain') for row in manifest['records'])
