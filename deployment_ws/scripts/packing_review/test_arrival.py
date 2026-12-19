"""Offline manual load lifecycle and measured identity checks, with no ROS graph."""
import json
from time import monotonic
from types import SimpleNamespace as Row

import pytest

from arrival import Arrival, TOPIC, PickupIdentity, guarded_ports


class FakeNode:
    def __init__(self):
        self.count = 0
        self.sent = []

    def count_publishers(self, topic):
        assert topic == TOPIC
        return self.count

    def get_clock(self):
        return Row(now=lambda: Row(nanoseconds=100))

    def create_publisher(self, kind, topic, qos):
        assert topic == TOPIC
        assert qos.depth == 1 and qos.reliability.name == 'RELIABLE'
        assert qos.durability.name == 'TRANSIENT_LOCAL'
        self.count += 1
        return Row(publish=lambda msg: self.sent.append(json.loads(msg.data)),
                   wait_for_all_acked=lambda timeout: True)

    def destroy_publisher(self, publisher):
        self.count -= 1


def test_identity_only_and_clear_on_cancel():
    node = FakeNode()
    session = Arrival(node)
    assert not node.sent and node.count == 0
    with pytest.raises(KeyboardInterrupt), session as first:
        assert node.sent == [dict(schema=2, id=first.instance_id, generation=first.generation)]
        assert first.instance_id and 0 < first.generation < 2**32 - 1
        raise KeyboardInterrupt
    assert node.sent[-1] == dict(schema=2, id='', generation=first.generation + 1)
    assert node.count == 0
    with Arrival(node) as second:
        assert second.instance_id != first.instance_id
    assert node.count == 0 and not node.sent[-1]['id']


def test_competing_writer_before_and_during_load():
    node = FakeNode()
    node.count = 1
    with pytest.raises(ValueError, match='CONFLICT'), Arrival(node):
        pytest.fail()
    assert not node.sent
    node.count = 0
    with pytest.raises(ValueError, match='CONFLICT'), Arrival(node):
        node.count += 1
    assert node.count == 1 and len(node.sent) == 1


def header(ns):
    return Row(stamp=Row(sec=0, nanosec=ns), frame_id='world')


class Ports:
    args = Row(max_age_ms=1)

    def __init__(self, arrival):
        self.arrival = arrival
        self.pickup = PickupIdentity(Row(count_publishers=lambda topic:0), {})
        self.calls = []
        self.domain = Row(valid=True, header=header(1_500_000), instance_id=arrival.instance_id,
                          generation=arrival.generation, box_id='detected_box', domain_sha256='abc')
        self.domains = [Row(**vars(self.domain))]
        self.box = Row(id='detected_box', header=self.domain.header)
        self.executor = self

    def now(self):
        return 2_000_000

    def spin_once(self, timeout_sec):
        raise TimeoutError('waiting for feedback')

    def measured_box(self, scan, deadline, files):
        self.calls.append('detect')
        return self.box, self.domain

    def rpc(self, name, service, request, deadline):
        self.calls.append(name)


@pytest.mark.parametrize('change', [
    dict(instance_id='old'), dict(generation=0), dict(header=header(100)),
    dict(header=header(200)), dict(header=header(2_000_001))])
def test_require_current_acquisition_before_detection(change):
    with Arrival(FakeNode()) as arrival:
        ports = guarded_ports(Ports)(arrival)
        vars(ports.domains[-1]).update(change)
        with pytest.raises(TimeoutError):
            ports.measured_box(None, monotonic()+1, {})
        assert not ports.calls


@pytest.mark.parametrize('change', [
    dict(valid=False), dict(instance_id='old'), dict(generation=0), dict(header=header(1_500_001)), dict(box_id='other')])
def test_reject_unrelated_measurement(change):
    with Arrival(FakeNode()) as arrival:
        ports = guarded_ports(Ports)(arrival)
        vars(ports.domain).update(change)
        with pytest.raises(ValueError, match='IDENTITY'):
            ports.measured_box(None, monotonic()+1, {})
        assert ports.calls == ['detect']


def test_prepare_checks_bound_measurement_again():
    with Arrival(FakeNode()) as arrival:
        ports = guarded_ports(Ports)(arrival)
        files = {}
        box, domain = ports.measured_box(None, monotonic()+1, files)
        assert json.loads(files['arrival.json'])['instance_id'] == arrival.instance_id
        request = Row(detection=box, generation=0, observation_id=domain.domain_sha256)
        name = '/joint_operation/prepare'
        with pytest.raises(ValueError, match='IDENTITY'):
            ports.rpc(name, None, request, None)
        request.generation = domain.generation
        ports.rpc(name, None, request, None)
        ports.domains[-1].instance_id = 'other'
        with pytest.raises(ValueError, match='IDENTITY'):
            ports.rpc(name, None, request, None)
        ports.domains[-1].instance_id = arrival.instance_id
        ports.now = lambda: 3_000_000
        with pytest.raises(ValueError, match='IDENTITY'):
            ports.rpc(name, None, request, None)
        assert ports.calls == ['detect', name]


def test_matching_invalid_feedback_preserves_detection_error():
    class Refused(Ports):
        def measured_box(self, scan, deadline, files):
            raise ValueError('NO_SEALABLE_PATCH')

    with Arrival(FakeNode()) as arrival:
        ports = guarded_ports(Refused)(arrival)
        ports.domains[-1].valid = False
        with pytest.raises(ValueError, match='NO_SEALABLE_PATCH'):
            ports.measured_box(None, monotonic()+1, {})


def test_profile_cannot_silently_fall_back_or_use_unrelated_acquisition():
    node = Row(count_publishers=lambda topic:1, create_subscription=lambda *args:None)
    with pytest.raises(ValueError, match='PROFILE_SOURCE'):
        PickupIdentity(node, {}).check_owner()
    with pytest.raises(ValueError, match='INVALID_PREVIEW_PROFILE'):
        PickupIdentity(node, dict(profile_sha256=''))
    with Arrival(FakeNode()) as arrival:
        ports = guarded_ports(Ports)(arrival)
        ports.pickup = PickupIdentity(node, dict(profile_sha256='a'*64))
        ports.pickup.messages.append(Row(data=json.dumps(dict(stamp_ns=1_499_999))))
        with pytest.raises(TimeoutError):
            ports.measured_box(None, monotonic()+1, {})
        assert ports.calls == ['detect']


@pytest.mark.parametrize('extra', [-1, 0, 1])
def test_delayed_depth_at_detection_buffer_boundary(extra):
    from luggage_msgs.msg import YoloBox, YoloDetections
    from sensor_msgs.msg import Image
    from std_msgs.msg import Header
    from study_frames import FrameStream

    node = Row(create_subscription=lambda *args: None)
    stream = FrameStream(node, Row(image_size=(8, 8), bbox=(0, 0, 8, 8)), 'cam', lambda **row: None)

    def detect(sequence):
        header = Header(frame_id='cam')
        header.stamp.sec, header.stamp.nanosec = divmod(10**9 + sequence * 10**9 // 30, 10**9)
        stream.receive(YoloDetections(header=header, instance_id='arrival', generation=1,
            frame_seq=sequence, image_width=8, image_height=8, detections=[YoloBox(bbox=[1, 1, 6, 6])]))
        return header

    header = detect(0)
    stream.rgb.append(Image(header=header, encoding='rgb8', width=8, height=8, step=24, data=bytes(192)))
    newer = stream.yolo.maxlen + extra

    def delayed_depth():
        for sequence in range(1, newer + 1):
            detect(sequence)
        stream.depth.append(Image(header=header, encoding='16UC1', width=8, height=8, step=16,
                                  data=bytes([1]) * 128))

    domain = Row(header=header, instance_id='arrival', generation=1)
    args = (Row(header=header), domain, Row(header=header), delayed_depth, monotonic() + 5, {})
    if newer < stream.yolo.maxlen:
        assert stream.join(*args).yolo.frame_seq == 0
        assert stream.track.sequence == newer
    else:
        with pytest.raises(ValueError, match='^CONTINUITY_GAP$'):
            stream.join(*args)
        assert stream.track.failure == 'CONTINUITY_GAP'
