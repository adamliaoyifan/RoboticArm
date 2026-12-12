"""Real CDR payloads and controlled receipt clocks at the detector boundary."""
import array
from pathlib import Path
import threading
import time

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

from luggage_perception.pickup_evidence import PickupEvidence, lookup, revoke
from luggage_perception import pickup_evidence_store
from luggage_perception.suction_input_capture import SuctionInputCapture


NS = 1_000_000_000
STAMP = 1_789_440_000 * NS


def image(offset=0, pixel=41):
    msg = Image(height=1, width=1, step=1, encoding='mono8', data=array.array('B', [pixel]))
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(STAMP + offset, NS)
    msg.header.frame_id = 'optical'
    return msg


def load(record):
    return {r['topic']: deserialize_message((Path(record['directory']) / r['file']).read_bytes(), Image)
            for r in record['records']}


def test_success_pins_actual_message_instead_of_last_or_same_stamp(tmp_path):
    capture = PickupEvidence(tmp_path, required_topics=('rgb', 'depth'))
    request = '../../raw'
    assert capture.begin(request, instance_id='box', generation=1)
    rgb = image(pixel=42)
    for frame in [image(), rgb, image(offset=1)]:
        capture.note('rgb', frame)
    capture.note('depth', image(2))
    capture.end(request, success=True, reason='ok', observation_id='o1',
                rgb_stamp_ns=STAMP, depth_stamp_ns=STAMP+2, selected={'rgb': rgb})
    capture.note('rgb', image(0, 43))
    assert not capture.begin(request)
    capture.close()
    assert capture.flush() and not capture.errors
    row = lookup(tmp_path, request, observation_id='o1')
    assert row['status'] == 'saved' and Path(row['directory']).parent == tmp_path
    assert load(row) == {'rgb': rgb, 'depth': image(2)}
    assert lookup(tmp_path, request, observation_id='o2')['status'] == 'observation_mismatch'
    assert lookup(tmp_path, 'unknown')['status'] == 'not_found'
    assert revoke(tmp_path, request)
    assert lookup(tmp_path, request)['status'] == 'revoked'


def test_slow_observation_keeps_exact_rgb_past_the_failure_window(tmp_path):
    now = [0]
    capture = PickupEvidence(tmp_path, clock_ns=lambda: now[0], required_topics=('rgb',))
    capture.begin('slow')
    capture.note('rgb', image(pixel=10))
    now[0] = 3 * NS
    capture.note('rgb', image(offset=1, pixel=11))
    capture.end('slow', success=True, reason='ok', rgb_stamp_ns=STAMP)
    capture.close()
    assert capture.flush()
    record = lookup(tmp_path, 'slow')
    assert record['status'] == 'saved'
    assert load(record)['rgb'].data[0] == 10


def test_two_second_failure_window_includes_late_and_marks_missing_depth(tmp_path):
    now = [0]
    capture = PickupEvidence(tmp_path, clock_ns=lambda: now[0], required_topics=('rgb', 'depth'))
    capture.note('rgb', image(0))
    capture.begin('a')
    now[0] = NS
    capture.note('rgb', image(1))
    now[0] = NS*3
    capture.end('a', success=False, reason='no_depth')
    assert not capture.flush(timeout=0)
    now[0] += NS
    capture.note('rgb', image(2))
    now[0] += NS + 1
    capture.note('depth', image(3))
    assert capture.flush()
    capture.close()
    row = lookup(tmp_path, 'a')
    assert row['reason'] == 'no_depth' and row['missing'] == {'depth': 'not_received'}
    assert [r['stamp_ns'] for r in row['records']] == [STAMP + 1, STAMP + 2]


def test_mismatches_and_expired_requests_never_borrow_the_next_success(tmp_path):
    capture = PickupEvidence(tmp_path, required_topics=('rgb', 'depth'))
    capture.begin('wrong-generation')
    capture.note('rgb', image())
    capture.end('wrong-generation', success=False, reason='generation_changed')
    capture.begin('expired', expires_at_ns=time.time_ns()-1)
    capture.end('expired', success=True, reason='ok')
    capture.begin('new')
    capture.note('rgb', image(1))
    capture.note('rgb', image(1))
    capture.end('new', success=True, reason='ok', rgb_stamp_ns=STAMP+1,
                depth_stamp_ns=STAMP+2, selected={'depth': image(3)})
    capture.close()
    assert capture.flush()
    wrong = lookup(tmp_path, 'wrong-generation')
    assert wrong['reason'] == 'generation_changed' and not wrong['success']
    assert wrong['missing']['post_window'] == 'closed_early'
    assert lookup(tmp_path, 'expired') == {'status': 'expired'}
    assert lookup(tmp_path, 'new')['missing'] == {'rgb': 'ambiguous', 'depth': 'stamp_mismatch'}


def test_background_io_never_holds_callback_lock_or_overfills_pinned_memory(tmp_path, monkeypatch):
    writing = threading.Event()
    release = threading.Event()
    serialize = pickup_evidence_store.serialize_message

    def slow_write(msg):
        writing.set()
        assert release.wait(3)
        return serialize(msg)

    monkeypatch.setattr(pickup_evidence_store, 'serialize_message', slow_write)
    capture = PickupEvidence(tmp_path, max_bytes=800, required_topics=('rgb',))
    capture.begin('a')
    capture.note('rgb', image(1))
    capture.note('rgb', image(2))
    assert capture.evictions == 1 and not writing.is_set()
    capture.end('a', success=True, reason='ok', rgb_stamp_ns=STAMP+2)
    assert writing.wait(2)
    assert not capture.note('rgb', image(3))
    assert 0 < capture.retained_bytes <= 800
    capture.close()
    assert not capture.flush(timeout=0)
    release.set()
    assert capture.flush()
    assert load(lookup(tmp_path, 'a'))['rgb'] == image(2)


def test_disk_budget_and_suction_pin_miss_are_explicit(tmp_path):
    capture = PickupEvidence(tmp_path / 'requests', max_disk_bytes=1, max_requests=1,
                             required_topics=('depth',))
    capture.begin('a', instance_id='box', generation=2)
    capture.note('depth', image())
    capture.end('a', success=True, reason='ok', depth_stamp_ns=STAMP,
                suction_capture=SuctionInputCapture(tmp_path / 'inputs'))
    assert not capture.begin('b')
    capture.close()
    assert capture.flush()
    row = lookup(tmp_path / 'requests', 'a')
    assert row['status'] == 'incomplete'
    assert row['missing'] == {'depth': 'disk_limit', 'suction_input': 'exact_input_missing'}
    assert not list(tmp_path.rglob('*.cdr'))


def test_reopen_keeps_existing_record_and_reports_damage(tmp_path):
    capture = PickupEvidence(tmp_path, required_topics=('depth',))
    capture.begin('a')
    capture.note('depth', image())
    capture.end('a', success=True, reason='ok', depth_stamp_ns=STAMP)
    capture.close()
    assert capture.flush()
    next_owner = PickupEvidence(tmp_path)
    assert not next_owner.begin('a')
    next_owner.close()
    next(tmp_path.rglob('*.cdr')).write_bytes(b'damaged')
    assert lookup(tmp_path, 'a') == {'status': 'corrupt_cdr', 'topic': 'depth'}


def test_ros_image_callback_and_local_request_lookup(tmp_path, monkeypatch):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('pickup_evidence_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    capture = PickupEvidence(tmp_path, required_topics=('rgb',))
    received = []

    def receive(msg):
        received.append(capture.note('rgb', msg))

    try:
        pub = node.create_publisher(Image, '~/test_rgb', 1)
        node.create_subscription(Image, '~/test_rgb', receive, 1)
        deadline = time.monotonic() + 5
        while not pub.get_subscription_count() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert pub.get_subscription_count()
        assert capture.begin('wire')
        pub.publish(image(1))
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert received == [True]
        capture.end('wire', success=True, reason='ok', rgb_stamp_ns=STAMP+1)
        assert capture.flush()
        assert load(lookup(tmp_path, 'wire'))['rgb'] == image(1)
    finally:
        capture.close()
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def test_previous_or_late_depth_cannot_hide_a_failure(tmp_path):
    now = [0]
    capture = PickupEvidence(tmp_path, clock_ns=lambda: now[0], required_topics=('rgb', 'depth'))
    now[0] = 3 * NS
    capture.note('depth', image(1))
    now[0] += 1
    capture.begin('unpaired')
    capture.note('rgb', image(4))
    capture.note('depth', image(2))  # a stale acquisition received inside the window
    now[0] += NS
    capture.end('unpaired', success=False, reason='no_cloud', source_lower_bound_ns=STAMP+3)
    now[0] += 1
    capture.note('depth', image(5))
    now[0] += 2 * NS
    capture.note('depth', image(6))
    assert capture.flush()
    capture.close()
    row = lookup(tmp_path, 'unpaired')
    assert row['status'] == 'incomplete'
    assert row['missing'] == {'depth': 'not_received_during_request'}
    assert [r['stamp_ns']-STAMP for r in row['records']] == [1, 4, 2, 5]
