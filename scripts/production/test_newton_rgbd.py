"""Pure checks for the PR10 RGB-D probe. No ROS graph, no hardware."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from newton_rgbd_probe import (depth_content_problem, detection_problems,
                               freshness_problems, identity_problems, idle_problems,
                               image_problem, info_problem, pairing_problems,
                               parse_arrival, rejection_problems, retry_problems,
                               unique_observation_problems, window_change_problem)

ARRIVAL = dict(model_name='carryon_42_1', generation=3)


def rgb_summary(**change):
    s = dict(encoding='rgb8', width=640, height=360, step=640 * 3,
             bigendian=0, n_bytes=360 * 640 * 3, stamp_ns=10**18 + 1,
             frame_id='camera_color_optical_frame')
    s.update(change)
    return s


def depth_summary(**change):
    s = dict(encoding='16UC1', width=640, height=360, step=640 * 2,
             bigendian=0, n_bytes=360 * 640 * 2, stamp_ns=10**18 + 1,
             frame_id='camera_depth_optical_frame')
    s.update(change)
    return s


def result_row(**change):
    s = dict(request_id='r1', observation_id='o1', success=True,
             instance_id=ARRIVAL['model_name'], generation=ARRIVAL['generation'],
             camera_epoch=2, rgb_stamp_ns=10**18 + 2, depth_stamp_ns=10**18 + 2)
    s.update(change)
    return s


def test_cli_help_lists_probe_contract():
    out = subprocess.run([sys.executable, Path(__file__).with_name('newton_rgbd_probe.py'),
                          '--help'], capture_output=True, text=True, check=True)
    assert 'OUTPUT' in out.stdout and '--idle-sec' in out.stdout


@pytest.mark.parametrize('payload,expected', [
    (json.dumps({'id': 'carryon_42_1', 'generation': 3}), ARRIVAL),
    (json.dumps({'id': 'carryon_42_1', 'generation': '3'}), ARRIVAL),
    ('', None), (json.dumps({'id': '', 'generation': 3}), None),
    (json.dumps({'id': 'x', 'generation': 0}), None),
    (json.dumps({'id': 'x', 'generation': 'nan'}), None), ('not json', None),
])
def test_arrival_requires_identity_and_positive_generation(payload, expected):
    assert parse_arrival(payload) == expected


def test_image_encoding_stride_dims_and_length_contract():
    assert image_problem('rgb', rgb_summary()) is None
    assert image_problem('depth', depth_summary()) is None
    assert 'encoding' in image_problem('rgb', rgb_summary(encoding='bgr8'))
    assert 'encoding' in image_problem('depth', depth_summary(encoding='32FC1'))
    assert 'step' in image_problem('rgb', rgb_summary(step=640 * 2))
    assert 'step' in image_problem('depth', depth_summary(step=640))
    assert 'bigendian' in image_problem('rgb', rgb_summary(bigendian=1))
    assert 'dims' in image_problem('rgb', rgb_summary(width=320))
    assert 'payload' in image_problem('depth', depth_summary(n_bytes=100))


def test_depth_pixels_must_be_clipped_millimetres_or_zero():
    assert depth_content_problem(dict(nonzero=1000, min_mm=260, max_mm=3000)) is None
    assert 'no valid pixels' in depth_content_problem(dict(nonzero=0))
    assert 'near clip' in depth_content_problem(dict(nonzero=1, min_mm=200, max_mm=3000))
    assert 'max clip' in depth_content_problem(dict(nonzero=1, min_mm=260, max_mm=4000))


def test_camera_info_intrinsics_contract():
    good = dict(width=640, height=360, k=[500.0, 0., 320., 0., 500., 180., 0., 0., 1.])
    assert info_problem(good) is None
    assert 'dims' in info_problem(dict(good, width=320))
    assert 'K invalid' in info_problem(dict(good, k=[0.0, 500.0, 320.0, 180.0]))
    assert 'K invalid' in info_problem(dict(good, k=[float('nan'), 500.0, 320.0, 180.0]))


def test_idle_fails_on_any_new_inference_or_semantic_product():
    stats = [dict(inference_count=1, stamp=1.0)]
    assert idle_problems(0, stats, {}, 100, 200, {}) == [
        'inference during idle: count 1 > baseline 0 (stamp 1.0)']
    assert idle_problems(1, stats, {}, 100, 200, {}) == []
    problems = idle_problems(0, [], {'/luggage/semantic/mask': 2,
                                     '/luggage/semantic/yolo_detections': 0}, 100, 200, {})
    assert problems == ['2 /luggage/semantic/mask messages during idle']
    assert 'clock' in idle_problems(0, [], {}, 100, 100, {})[0]
    streams = {'raw rgb': (75, 75, 0.5)}
    assert idle_problems(0, [], {}, 100, 200, streams) == []
    streams = {'raw rgb': (40, 75, 0.5)}
    assert 'floor' in idle_problems(0, [], {}, 100, 200, streams)[0]
    streams = {'raw rgb': (80, 75, 2.5)}
    assert 'gap' in idle_problems(0, [], {}, 100, 200, streams)[0]


def test_freshness_rejects_stale_or_mismatched_selections():
    base = dict(rgb_stamp_ns=10**18 + 2, depth_stamp_ns=10**18 + 2)
    assert freshness_problems(base, 10**18 + 1, 10**18 + 1, 10**18 + 3, 10**18) == []
    stale = dict(base, rgb_stamp_ns=10**18, depth_stamp_ns=10**18)
    problems = freshness_problems(stale, 10**18 + 1, 10**18 + 1, 10**18 + 3, 10**18)
    assert sum('lower bound' in p for p in problems) == 4
    split = dict(base, depth_stamp_ns=10**18 + 3)
    assert any('co-stamped' in p for p in
               freshness_problems(split, 0, 0, 10**18 + 4, 10**18))
    aged = dict(base, rgb_stamp_ns=10**18 - 9 * 10**9, depth_stamp_ns=10**18 - 9 * 10**9)
    assert any('age' in p for p in freshness_problems(aged, 0, 0, 10**18, 8 * 10**9))
    assert any('missing' in p for p in freshness_problems(
        dict(base, rgb_stamp_ns=None), 0, 0, 0, 10**18))


def test_pairing_requires_exact_stamp_across_all_eight_streams():
    selected = 10**18 + 2
    stamps = {selected}
    assert pairing_problems(stamps, stamps, stamps, stamps,
                            (stamps, stamps, stamps, stamps), selected) == []
    mirror = (stamps, stamps, stamps, set())
    problems = pairing_problems(stamps, stamps, stamps, stamps, mirror, selected)
    assert problems == [f'selected stamp {selected} absent from mirror depth info']


def test_identity_binds_result_to_the_arrival_and_request():
    assert identity_problems(result_row(), ARRIVAL, 'r1') == []
    wrong = result_row(instance_id='other', generation=9, camera_epoch=None)
    problems = identity_problems(wrong, ARRIVAL, 'r2')
    assert len(problems) == 4 and any('request_id' in p for p in problems)


def test_detection_evidence_and_epoch_restart_are_flagged():
    assert detection_problems(row_with_luggage()) == []
    empty = result_row(luggage=[])
    assert detection_problems(empty) == ['0 DetectedLuggage entries in result']
    problems = detection_problems(result_row(luggage=[dict(
        width=0.0, depth=0.3, height=0.2, top_surface_valid=False,
        height_valid=False, suction_candidates=[])]))
    assert len(problems) == 4


def row_with_luggage():
    return result_row(luggage=[dict(width=0.4, depth=0.3, height=0.25, yaw_valid=True,
                                    top_surface_valid=True, height_valid=True,
                                    suction_candidates=[{'score': 1.0}])])


def test_same_id_retry_returns_cached_observation_only():
    assert retry_problems(result_row(), result_row(), 0.4) == []
    fresh = result_row(observation_id='o2')
    problems = retry_problems(result_row(), fresh, 0.4)
    assert any('observation_id' in p for p in problems)
    assert any('cache' in p for p in retry_problems(result_row(), result_row(), 9.0))
    failed = result_row(success=False, reason='BUSY')
    assert any('retry failed' in p for p in retry_problems(result_row(), failed, 0.1))


@pytest.mark.parametrize('case,reason', [
    ('stale_instance', 'DETECT_STALE_INSTANCE'),
    ('expired_window', 'DETECT_NO_CLOUD'),
    ('request_id_conflict', 'REQUEST_ID_CONFLICT'),
])
def test_rejections_must_fail_without_an_observation(case, reason):
    assert rejection_problems(case, dict(success=False, reason=reason), reason) == []
    problems = rejection_problems(case, dict(success=True, reason=reason,
                                             observation_id='x'), reason)
    assert len(problems) == 2
    assert 'reason' in rejection_problems(
        case, dict(success=False, reason='BUSY'), reason)[0]


def test_two_requests_never_share_one_observation_slot():
    rows = [result_row(request_id='a', observation_id='o1'),
            result_row(request_id='b', observation_id='o2')]
    assert unique_observation_problems(rows) == []
    rows.append(result_row(request_id='c', observation_id='o1'))
    assert unique_observation_problems(rows) == ['observation o1 shared by a and c']


def test_window_identity_change_cannot_complete_an_old_request():
    assert window_change_problem('carryon_42_1', 3, ARRIVAL) is None
    assert window_change_problem('carryon_42_1', 4, ARRIVAL) == (
        'arrival generation 3 changed to 4 mid-request')
    assert window_change_problem('other', 3, ARRIVAL) == (
        'arrival model_name carryon_42_1 changed to other mid-request')


def test_instance_masks_are_kept_only_at_their_actual_stamp(tmp_path):
    from newton_rgbd_probe import Probe
    from sensor_msgs.msg import Image
    probe = Probe(tmp_path, None)
    image = Image(encoding='mono16', width=640, height=360, step=1280)
    image.header.stamp.nanosec = 42
    probe._on_instance(image)
    assert not probe.instances
    image.data = bytes(1280*360)
    probe._on_instance(image)
    assert probe.instances == {42: bytes(image.data)}
