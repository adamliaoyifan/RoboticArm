import gzip
import json

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from uld_occ_observer.srv import GetSnapshot, ReadCells, ReleaseSnapshot

from test_saturation_decision import ROOT, replace_bytes, replace_rows, terminal
from verify_live_decision import sha256, verify_terminal_decision


pytestmark = pytest.mark.skipif(not ROOT.is_dir(), reason='5feb1513 captures not installed')


@pytest.fixture
def refusal():
    world, report, _ = terminal('R06')
    return world, report


def change_server(monkeypatch, journal, row, raw):
    stored = gzip.compress(raw, mtime=0)
    row.update(bytes=len(raw), sha256=sha256(raw), stored_bytes=len(stored), stored_sha256=sha256(stored))
    replace_bytes(monkeypatch, journal.parent/row['file'], stored)


@pytest.mark.parametrize('fault', ['foreign', 'refused', 'missing', 'duplicate', 'backwards', 'late', 'trailing'])
def test_terminal_capture_must_finish_the_exact_release_before_scene(monkeypatch, refusal, fault):
    world, report = refusal
    path = world/'operation/prepare/boundaries.jsonl'
    rows = list(map(json.loads, path.read_text().splitlines()))
    sent, reply, scene = rows[549:552]
    assert sent['boundary'] == 'observer_release_request' and reply['boundary'] == 'observer_release_response'
    if fault == 'foreign':
        change_server(monkeypatch, path, sent, serialize_message(ReleaseSnapshot.Request(handle='foreign')))
    elif fault == 'refused':
        change_server(monkeypatch, path, reply, serialize_message(ReleaseSnapshot.Response(status='REFUSED')))
    elif fault == 'missing':
        reply['boundary'] = 'unrelated'
    elif fault == 'duplicate':
        scene['boundary'] = reply['boundary']
    elif fault == 'backwards':
        sent['boundary'], reply['boundary'] = reply['boundary'], sent['boundary']
    elif fault == 'late':
        reply['monotonic_ns'] = scene['monotonic_ns'] + 1
    else:
        raw = gzip.decompress((path.parent/reply['file']).read_bytes())
        change_server(monkeypatch, path, reply, raw+b'x')
    replace_rows(monkeypatch, path, rows)
    with pytest.raises(ValueError, match='SATURATION_LEASE_'):
        verify_terminal_decision(world, report)


@pytest.mark.parametrize('token', [b'1:373', b'1:423', b'1:425', b'2:424'])
def test_matching_every_page_cannot_reuse_another_lease(monkeypatch, refusal, token):
    world, report = refusal
    path = world/'operation/prepare/boundaries.jsonl'
    rows = list(map(json.loads, path.read_text().splitlines()))
    for row in rows[520:550]:
        if row['boundary'] == 'observer_get_snapshot_response' or row['boundary'].endswith('_request'):
            raw = gzip.decompress((path.parent/row['file']).read_bytes())
            assert raw.count(b'1:424') == 1
            change_server(monkeypatch, path, row, raw.replace(b'1:424', token))
    replace_rows(monkeypatch, path, rows)
    with pytest.raises(ValueError, match='SATURATION_LEASE_TOKEN'):
        verify_terminal_decision(world, report)


@pytest.mark.parametrize('index,schema,field,value,reason', [
    (1076, GetSnapshot.Request, 'allow_stale', True, 'DRIVER_LEASE'),
    (1077, GetSnapshot.Response, 'stale', True, 'DRIVER_LEASE'),
    (1081, ReleaseSnapshot.Request, 'handle', '1:424', 'DRIVER_LEASE_RELEASE'),
    (1082, ReleaseSnapshot.Response, 'status', 'BUSY', 'DRIVER_LEASE_RELEASE'),
    (1088, GetSnapshot.Request, 'allow_stale', False, 'DRIVER_LEASE'),
    (1092, ReadCells.Request, 'handle', '1:424', 'DIAGNOSTIC_PAGE'),
    (1114, ReleaseSnapshot.Request, 'handle', '1:424', 'DRIVER_LEASE_RELEASE'),
    (1116, ReleaseSnapshot.Response, 'status', 'BUSY', 'DRIVER_LEASE_RELEASE')])
def test_terminal_driver_owns_the_pin_and_diagnostic_pages(monkeypatch, refusal, index, schema, field, value, reason):
    world, report = refusal
    row = report['records'][index]
    path = world/'operation/driver'/row['file']
    message = deserialize_message(path.read_bytes(), schema)
    assert getattr(message, field) != value
    setattr(message, field, value)
    raw = serialize_message(message)
    row.update(bytes=len(raw), sha256=sha256(raw))
    replace_bytes(monkeypatch, path, raw)
    with pytest.raises(ValueError, match='SATURATION_' + reason):
        verify_terminal_decision(world, report)


@pytest.mark.parametrize('field,value', [('age_ns', -1), ('surface_columns', 0), ('elevation_evidence_digest', '0'*64)])
def test_failure_map_receipt_requires_the_diagnostic_capture(monkeypatch, refusal, field, value):
    world, report = refusal
    row = report['records'][1115]
    assert row['ros_type'] == 'raw_bytes' and row['file'].endswith('_failure_map_receipt.cdr')
    path = world/'operation/driver'/row['file']
    receipt = json.loads(path.read_bytes())
    receipt[field] = value
    raw = json.dumps(receipt).encode()
    row.update(bytes=len(raw), sha256=sha256(raw))
    replace_bytes(monkeypatch, path, raw)
    with pytest.raises(ValueError, match='SATURATION_DIAGNOSTIC_RECEIPT'):
        verify_terminal_decision(world, report)


@pytest.mark.parametrize('start,end,allowed', [(1082, 1087, True), (1082, 1088, False), (1116, 1115, True)])
def test_async_release_may_overlap_other_work_until_next_acquisition(monkeypatch, refusal, start, end, allowed):
    world, report = refusal
    folder = world/'operation/driver'
    records = report['records']
    first, last = sorted((start, end))
    times = [r['wall_monotonic'] for r in records[first:last+1]]
    records.insert(end, records.pop(start))
    for i, stamp in enumerate(times, first):
        row = records[i]
        path = folder/row['file']
        row.update(file=f'{i:04d}_' + path.name.split('_', 1)[1], wall_monotonic=stamp)
        replace_bytes(monkeypatch, folder/row['file'], path.read_bytes())
    if allowed:
        verify_terminal_decision(world, report)
    else:
        with pytest.raises(ValueError, match='SATURATION_DRIVER_LEASE_ORDER'):
            verify_terminal_decision(world, report)
