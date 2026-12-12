"""Synthetic traces for the offline probe. No ROS graph or hardware is used."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from orin_dds_traffic import measure
from orin_perception_probe import compare


def run_probe(tmp_path, mode, *inputs):
    paths = []
    for index, value in enumerate(inputs):
        path = tmp_path / str(index)
        if isinstance(value, list):
            path.write_text(''.join(json.dumps(row) + '\n' for row in value))
        else:
            path.write_text(json.dumps(value))
        paths.append(path)
    output = tmp_path / 'report.json'
    subprocess.run([sys.executable, Path(__file__).with_name('orin_perception_probe.py'),
                    mode, *paths, '--output', output], check=True)
    report = json.loads(output.read_text())
    assert set(report['input_sha256']) == set(map(str, paths))
    return report


def observations():
    for i in range(1, 101):
        stamp = 1_700_000_000_000_000_000 + i
        yield dict(request_id=f'request-{i}', observation_id=f'observation-{i}',
                   instance_id='box', generation=2, camera_epoch=1, started_ns=100,
                   finished_ns=100 + i * 1_000_000, source_lower_bound_ns=stamp - 1,
                   rgb_stamp_ns=stamp, depth_stamp_ns=stamp, success=True, inference_count=2)


def test_cli_aligns_requests_and_keeps_integer_stamp_identity(tmp_path):
    rows = list(observations())
    cold = dict(rows[0], phase='cold', finished_ns=900_000_100)
    candidate = [dict(r, finished_ns=r['finished_ns'] + 1_000_000) for r in reversed(rows)]
    candidate[0]['depth_stamp_ns'] += 1
    report = run_probe(tmp_path, 'compare', [cold, *rows], candidate)
    assert report['status'] == 'pass' and report['paired'] == 100
    assert report['baseline']['cold_ms'] == [900]
    assert report['baseline']['elapsed_ms'] == pytest.approx(dict(count=100, p50=50.5, p95=95.05))
    assert report['candidate']['elapsed_ms']['p95'] == pytest.approx(96.05)
    assert report['changed_stamps'] == ['request-100']
    assert report['candidate']['inference_count']['p95'] == 2
    assert report['candidate']['compute_ms'] == dict(count=0, p50=None, p95=None)


def test_missing_observation_is_not_a_faster_run(tmp_path):
    report = run_probe(tmp_path, 'compare', list(observations()), list(observations())[:-1])
    assert report['status'] == 'not_evaluated' and report['paired'] == 99
    assert report['candidate']['missing_pair_ids'] == ['request-100']
    assert report['baseline']['counts']['raw_success'] == 100
    assert report['candidate']['counts']['raw_success'] == 99


@pytest.mark.parametrize('change,reason', [
    (dict(success=False, reason='TIMEOUT'), 'timeout'),
    (dict(success=False, reason='no_depth'), 'failed'),
    (dict(observation_id=''), 'missing_result'),
    (dict(rgb_stamp_ns=1_700_000_000_000_000_000), 'stale'),
    (dict(depth_stamp_ns=1.7e18), 'missing_time'),
    (dict(finished_ns=30), 'reversed_time'),
    (dict(camera_epoch=None), 'missing_identity'),
    (dict(request_id='request-100'), 'duplicate'),
])
def test_invalid_terminal_cannot_count_as_pair(change, reason):
    candidate = list(observations())
    candidate[0].update(change)
    report = compare(observations(), candidate)
    assert report['status'] == 'not_evaluated' and report['paired'] < 100
    assert report['candidate']['counts'][reason] == 1


def test_unmatched_generation_and_extra_rows_cannot_hide_a_regression():
    candidate = list(observations())
    candidate[0]['generation'] = 3
    report = compare(observations(), candidate)
    assert report['status'] == 'not_evaluated' and report['identity_mismatch'] == ['request-1']
    candidate = list(observations())
    for row in candidate[-6:]:
        row['finished_ns'] *= 2
    assert compare(observations(), candidate)['status'] == 'fail'
    assert compare(observations(), candidate + [candidate[0]])['status'] == 'not_evaluated'


def capture():
    return dict(link='planning', start_ns=0, end_ns=400, complete=True, dropped_packets=0,
                writers={'a': '/image', 'b': '/result'}, windows=[
                    dict(name='idle', start_ns=10, end_ns=100),
                    dict(name='debug', start_ns=100, end_ns=200, positive_control_topic='/image'),
                    dict(name='ordinary', start_ns=200, end_ns=300)])


def packets():
    return [
        dict(kind='DATA', writer_guid='a', sequence=1, stamp_ns=9, bytes=15),
        dict(kind='DISCOVERY', stamp_ns=10, bytes=49),
        dict(kind='CONTROL', stamp_ns=99, bytes=23),
        dict(kind='DATA_FRAG', writer_guid='a', sequence=2, fragment=1, stamp_ns=100, bytes=40),
        dict(kind='DATA_FRAG', writer_guid='a', sequence=2, fragment=2, stamp_ns=101, bytes=30),
        dict(kind='DATA_FRAG', writer_guid='a', sequence=2, fragment=2, stamp_ns=199, bytes=30),
        dict(kind='DATA', writer_guid='a', sequence=1, stamp_ns=200, bytes=15),
        dict(kind='DATA', writer_guid='b', sequence=1, stamp_ns=250, bytes=25),
        dict(kind='DATA', writer_guid='a', sequence=3, stamp_ns=300, bytes=45),
    ]


def test_cli_passive_capture_separates_discovery_fragments_and_retries(tmp_path):
    report = run_probe(tmp_path, 'traffic', capture(), packets())
    assert report['status'] == 'complete'
    idle, debug, ordinary = report['windows']
    assert (idle['discovery_bytes'], idle['control_bytes'], idle['data_bytes']) == (49, 23, 0)
    assert idle['writers'] == {}
    assert debug['writers']['a'] == dict(topic='/image', samples=1, data_bytes=70,
        retransmitted_bytes=30, submessages={'DATA_FRAG': 3})
    assert ordinary['writers']['a']['samples'] == 0
    assert ordinary['writers']['b']['topic'] == '/result'
    assert ordinary['writers']['b']['samples'] == 1
    assert (ordinary['data_bytes'], ordinary['retransmitted_bytes']) == (25, 15)


def test_incomplete_captures_do_not_establish_absence():
    spec = capture()
    del spec['writers']['a']
    report = measure(spec, packets())
    assert report['status'] == 'not_evaluated'
    assert 'missing_positive_control:debug' in report['missing']
    assert report['windows'][1]['unassigned_bytes'] == 100
    assert measure(dict(capture(), dropped_packets=1), packets())['status'] == 'not_evaluated'
    with pytest.raises(ValueError):
        measure(capture(), reversed(packets()[:-1]))


def test_history_checks_each_cdr_before_counting(tmp_path):
    import gzip
    import hashlib
    from orin_perception_inventory import history

    raw = b'camera frame'
    path = tmp_path / 'capture'
    path.mkdir()
    (path / 'frame.gz').write_bytes(gzip.compress(raw))
    frame = dict(file='frame.gz', raw_bytes=len(raw), topic='/camera',
                 sha256=hashlib.sha256(raw).hexdigest())
    (path / 'manifest.json').write_text(json.dumps(dict(records=[frame], history_ns=120)))
    assert history(tmp_path, dict(acquisition='capture'))['counts'] == {'/camera': 1}
    (path / 'frame.gz').write_bytes(gzip.compress(raw[:-1]))
    with pytest.raises(ValueError, match='hash/size mismatch'):
        history(tmp_path, dict(acquisition='capture'))
