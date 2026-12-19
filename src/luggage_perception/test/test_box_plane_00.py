"""Measurement rules for the read-only Orin probe."""

import pytest

from luggage_perception.eval.box_plane_bench import p95, read_recording, summarize


def sample(kind, stamp=1, arrival=100, **fields):
    row = dict(kind=kind, session='lab', stamp_ns=stamp, arrival_ns=arrival, ros_ns=500,
               generation=4, instance_id='box', frame_id='world', reason='')
    if kind == 'D':
        row['box_stamp_ns'] = stamp
    row.update(fields)
    return row


def test_deduplication_and_box_stamp():
    rows = []
    for stamp in range(1, 11):
        rows += [sample('YOLO', stamp), sample('D', stamp, valid=stamp <= 8)]
    rows += [sample('D', valid=True), sample('D', 11, valid=True, box_stamp_ns=12)]
    report = summarize(rows, 100, 30)
    assert report['counts']['YOLO'] == 10
    assert report['counts']['D'] == 8
    assert report['diagnostics']['duplicates'] == report['identity_errors'] == 1
    assert report['loss_counts'] == {'published': 8, 'geometry_rejected': 2}
    assert report['loss_delta'] == 0


def test_empty_and_clock_reversal():
    assert summarize([], 100, 30)['status'] == 'not_evaluated'
    rows = [sample('YOLO'), sample('YOLO', ros_ns=499)]
    report = summarize(rows, 100, 30)
    assert report['status'] == 'not_evaluated'
    assert report['clock_jump'] and rows[1]['segment'] == 1


def test_tail_and_warmup_do_not_inflate_rates():
    rows = [sample('G', 2, arrival=98, valid=True), sample('G', 2, valid=True),
            sample('trace', event='joined', mono_ns=100),
            sample('trace', event='tf_ready', mono_ns=101),
            sample('G', arrival=1000000100, valid=True),
            sample('D', arrival=1000000101, valid=True)]
    report = summarize(rows, 100, 1)
    assert report['counts']['G'] == report['counts']['D'] == 0
    assert report['stamps_ns']['G_with_tail'] == [1]
    assert report['ratios'] == {'G/J': 1, 'D/J': 1}
    assert report['match_to_g_p95_ms'] == 1000
    assert report['g_before_d_fraction'] == 1


def test_tf_and_replacement():
    rows = [sample('YOLO', i) for i in range(1, 5)]
    rows += [sample('trace', 1, event='no_tf'), sample('trace', 2, event='replaced'),
             sample('trace', 3, event='joined', mono_ns=100)]
    report = summarize(rows, 100, 30)
    assert report['counts']['J'] == 0
    assert report['loss_counts'] == dict(no_tf=1, replaced=1, pending=1, unpaired=1)


def test_domain_requires_full_identity_even_when_arrival_reordered():
    rows = [sample('V', valid=True), sample('D', valid=True),
            sample('V', 2, valid=True, generation=2), sample('D', 2, valid=True),
            sample('V', 3, valid=True, instance_id=''), sample('D', 3, valid=True, instance_id='')]
    report = summarize(rows, 100, 30)
    assert report['counts']['V'] == 1
    assert report['identity_errors'] == 2
    assert report['diagnostics']['missing_id_V'] == 1


def test_map_identity_and_sensor_dedup():
    board = dict(epoch=3, geometry_hash='g', config_digest='c')
    receipt = sample('O', status='INTEGRATED', sensor_id='camera',
                     accepted_points=2, hit_keys=1, free_keys=0, **board)
    rows = [dict(kind='validity', data=dict(state='VALID', **board), ros_ns=500, arrival_ns=99),
            receipt, receipt.copy(), dict(receipt, sensor_id='lidar'),
            dict(receipt, stamp_ns=2, epoch=1), dict(receipt, stamp_ns=3, hit_keys=0)]
    assert summarize(rows, 100, 30)['counts']['O'] == 2


def test_nearest_rank_and_recording_guard(tmp_path):
    assert p95(range(1, 21)) == 19
    assert p95([]) is None
    (tmp_path / 'cases.bin').write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='digest'):
        read_recording(tmp_path, 'cases.bin')
