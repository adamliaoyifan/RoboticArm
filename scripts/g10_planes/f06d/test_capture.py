"""Exercise continuity, recapture and refusal at the C counting boundary."""
from types import SimpleNamespace as Row

from luggage_msgs.msg import YoloBox, YoloDetections
from luggage_description.sensor_extrinsics import CAMERA
from luggage_perception.pickup_region import PickupRegion
import pytest

from fixture import Fixture, capture, confirm
from study_capture import (CONFIG, StudyCapture, fixed_profile, require_anchor, require_fresh,
                           unique_sources)
from study_frames import Continuity

ROI = (0, 0, 300, 200)


def observation(seq, *, stamp=10**9, x=0, width=100, count=1, held=False):
    msg = YoloDetections(instance_id='same', generation=7, frame_seq=seq, image_width=300, image_height=200)
    msg.header.frame_id = CAMERA
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    msg.detections = [YoloBox(bbox=[x, 0, x+width, 100], held=held) for _ in range(count)]
    return msg


def test_inclusive_limits():
    track = Continuity('same', 7, ROI, CAMERA)
    track.observe(observation(1))
    row = track.observe(observation(2, stamp=2*10**9, width=50))
    assert row['adjacent_iou'] == row['initial_iou'] == .5 and row['gap_ns'] == 10**9
    require_fresh(1, 0, 10**10 + 1)
    require_anchor([(2, (.001,)*6)], (1, (0.,)*6))


@pytest.mark.parametrize('change, reason', [
    ('same-id-swap', 'TARGET_CHANGED'), ('iou49', 'TARGET_CHANGED'),
    ('gradual', 'TARGET_CHANGED'), ('adjacent', 'TARGET_CHANGED'),
    ('gap', 'CONTINUITY_GAP'), ('dropped', 'CONTINUITY_GAP'),
    ('empty', 'TARGET_LOST_OR_AMBIGUOUS'), ('two', 'TARGET_LOST_OR_AMBIGUOUS'),
    ('held', 'TARGET_LOST_OR_AMBIGUOUS'), ('reset', 'TRACK_RESET'),
    ('repeat', 'NONINCREASING_STAMP'), ('backwards', 'NONINCREASING_STAMP'),
    ('old-domain', 'REUSED_OBSERVATION'), ('wrong-stamp', 'STALE_CAPTURE'),
    ('duplicate', 'UNIQUE_PUBLISHER_REQUIRED'), ('clock', 'CLOCK_ROLLBACK'),
    ('config', 'PICKUP_CONFIGURATION_CHANGED'), ('joint', 'OBSERVATION_POSE_CHANGED'),
    ('map', 'MAP_CHANGED'), ('age', 'STALE_CAPTURE'),
])
def test_refusal_and_new_load(change, reason):
    f = Fixture()
    track = Continuity('same', 7, ROI, CAMERA)
    track.observe(observation(1))
    msg = observation(2, stamp=2*10**9)
    if change == 'same-id-swap':
        msg.detections[0].bbox = [150, 0, 250, 100]
    if change == 'iou49':
        msg.detections[0].bbox = [0, 0, 49, 100]
    if change in ('gradual', 'adjacent'):
        track.observe(observation(2, stamp=1500000000, x=30))
        msg = observation(3, stamp=2*10**9, x=60) if change == 'gradual' else observation(
            3, stamp=2*10**9, width=50)
    if change == 'gap':
        msg.header.stamp.nanosec = 10000000
    if change == 'dropped':
        msg.frame_seq += 1
    if change == 'empty':
        msg.detections = []
    if change == 'two':
        msg.detections *= 2
    if change == 'held':
        msg.detections[0].held = True
    if change == 'reset':
        msg.generation += 1
    if change in ('repeat', 'backwards'):
        msg.header.stamp.sec = int(change == 'repeat')
    endpoint = Row(node_name='test', endpoint_gid=[1])
    node = Row(get_publishers_info_by_topic=lambda topic: [endpoint])
    sources = unique_sources(node)
    if change == 'duplicate':
        node.get_publishers_info_by_topic = lambda topic: [endpoint, endpoint]
    source = Row(epoch='2', map_revision=1, config_digest='a', geometry_hash='b')
    ports = Row(node=node, arrival=Row(require_owner=lambda: None),
                now=lambda: 9 if change == 'clock' else 10, receipts=[])
    if change == 'map':
        ports.receipts = [Row(identity=Row(epoch=2, map_revision=2, config_digest='a', geometry_hash='b'))]
    owner = Row(ports=ports, stream=Row(track=track), sources=sources, _last_clock=10,
                captured=Row(source=source), region=PickupRegion.load(CONFIG/'g10_pickup.yaml'),
                profile=Row(model=Row(identity_hash='contact'), camera_sha256='camera'))
    params = {'/semantic_segmenter': [str(CONFIG/'g10_pickup.yaml')],
              '/luggage_detector': ['g10', 'contact', 'changed' if change == 'config' else 'camera'],
              '/joint_operation_prepare': ['g10', 'contact', [], []]}
    ports.parameters = lambda name, keys, deadline: params[name]
    errors = []

    def acquire(*args):
        try:
            track.observe(msg)
            StudyCapture._guard(owner)
            StudyCapture._configuration(owner, 1.)
            require_anchor([(2, (.0011 if change == 'joint' else 0.,)*6)], (1, (0.,)*6))
            require_fresh(2, 1, 10**10 + (3 if change == 'age' else 2))
        except ValueError as error:
            errors.append(str(error))
            raise
        fresh = capture(*args)
        if change == 'old-domain':
            fresh.domain.domain_sha256 = f.box.evidence.initial_domain_sha256
        if change == 'wrong-stamp':
            fresh.detection.header.stamp.nanosec = 0
        return fresh

    f.capture = acquire
    command = confirm(f.select())
    result = f.session.confirm(command)
    diagnostic = errors[0] if errors else result.diagnostic
    assert diagnostic.startswith(reason)
    assert f.session.read().state == 'WAITING'
    if track.failure:
        with pytest.raises(ValueError, match=reason):
            track.observe(observation(3, stamp=3*10**9))
    f.capture = capture
    next_command = confirm(f.select(), 'new-load')
    assert f.session.confirm(command).diagnostic == 'STALE_VIEW'
    assert f.calls == ['capture']
    assert f.session.confirm(next_command).result.diagnostic == 'COUNTED'
    assert f.calls == ['capture', 'capture', 'prepare']


def test_old_launch_missing_digest():
    args = Row(stationary_window_ms=500, stationary_tolerance_rad=.001, max_age_ms=10000,
               service_timeout_s=20, prepare_budget_s=30)
    with pytest.raises(ValueError, match='G10_PROFILE_DIGEST_REQUIRED'):
        fixed_profile(Row(args=args, launch={}))
