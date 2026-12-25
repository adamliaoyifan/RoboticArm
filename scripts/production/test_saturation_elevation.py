import gzip
import json
from pathlib import Path
import struct

import pytest
from luggage_mapping.observer import ObserverConfiguration
from rclpy.serialization import deserialize_message, serialize_message
from uld_occ_observer.srv import (GetSnapshot, ReadCells, ReadElevationStatsV1, ReadMeasuredTop,
                                  ReadSurface, ReleaseSnapshot)

from chain_scene import execution_snapshot
import verify_live_decision as judge


R01 = (Path(__file__).resolve().parents[2]/'docs/status/evidence/sim-mainline'
       /'closure_w2_10r.20261224_5feb1513/R01/world/operation')
pytestmark = pytest.mark.skipif(not R01.is_dir(), reason='R01 diagnostics not installed')


@pytest.fixture(scope='module')
def box():
    report = json.loads((R01/'driver/manifest.json').read_bytes())
    completed = len(report['completed_boxes'])
    prefix = dict(report, cycles=report['cycles'][:-1], records=[
        r for r in report['records'] if r['file'] not in report['cycles'][-1]['prepare_records']])
    attempt = judge.index_cycles(R01, prefix, completed)[0]
    certificates = judge.index_certificates(R01/'prepare', completed)
    transaction = judge.latest_transaction(json.loads((R01/'operation_state.json').read_bytes()), completed)
    launch = json.loads((R01/'launch.json').read_bytes())
    execution = judge.single(R01/'execution', '*_'+attempt['cycle']['plan_digest'][:16])

    def check(saturation=True):
        return judge.audit_box(R01/'driver', R01, launch, dict(prefix, until_saturation=saturation),
                               attempt, transaction, dict(certificates))[0]['top_ratio']

    return execution, check


def rewrite(monkeypatch, folder, name, schema, change):
    path = folder/name
    manifest = json.loads((folder/'manifest.json').read_bytes())
    record, = [r for r in manifest['records'] if r['file'] == name]
    raw = gzip.decompress(path.read_bytes())
    value = deserialize_message(raw, schema) if schema else json.loads(raw)
    change(value)
    raw = serialize_message(value) if schema else json.dumps(value).encode()
    stored = gzip.compress(raw, mtime=0)
    manifest['bytes'] += len(stored) - record['stored_bytes']
    record.update(sha256=judge.sha256(raw), stored_sha256=judge.sha256(stored),
                  bytes=len(raw), stored_bytes=len(stored))
    changed = {path: stored, folder/'manifest.json': json.dumps(manifest).encode()}
    original = Path.read_bytes
    monkeypatch.setattr(Path, 'read_bytes', lambda p: changed[p] if p in changed else original(p))


def test_invalid_elevation_cannot_retain_reported_coverage(monkeypatch, box):
    folder, check = box
    assert check() == 446/560
    rewrite(monkeypatch, folder, '01203_observer_read_elevation_stats_v1_response.gz',
            ReadElevationStatsV1.Response, lambda page: setattr(page, 'valid', [False]*len(page.valid)))
    assert check(False) == 446/560
    with pytest.raises(ValueError, match='ELEVATION_GRID_MISMATCH'):
        check()


@pytest.fixture(scope='module')
def capture(box):
    folder, _ = box
    path = judge.single(R01/'map_owner', '*/geometry.yaml')
    config = ObserverConfiguration.load(path, path.with_name('observer.yaml'))
    launch = json.loads((R01/'launch.json').read_bytes())
    receipt = json.loads(gzip.decompress((folder/'01213_observed_release.json.gz').read_bytes()))
    source = judge.OperationMapSource(**receipt['source'])
    records = json.loads((folder/'manifest.json').read_bytes())['records']
    goal = judge.deserialize_message(gzip.decompress((folder/records[0]['file']).read_bytes()),
                                     judge.ExecuteJointOperationV2.Goal)

    def snapshot():
        journal = json.loads((folder/'manifest.json').read_bytes())['records']
        rows = [(r['file'][6:-3], r) for r in journal if r['file'] < '01213_']
        return execution_snapshot(folder, rows, config, launch, goal.plan.request_id, source)

    return config, snapshot


@pytest.mark.parametrize('name,schema,field,value', [
    ('01174_observer_get_snapshot_request.gz', GetSnapshot.Request, 'max_age_ms', 60000),
    ('01175_observer_get_snapshot_response.gz', GetSnapshot.Response, 'age_ns', 1_000_000_001),
    ('01175_observer_get_snapshot_response.gz', GetSnapshot.Response, 'stale', True),
    ('01178_observer_read_surface_request.gz', ReadSurface.Request, 'handle', 'foreign'),
    ('01179_observer_read_surface_response.gz', ReadSurface.Response, 'done', False),
    ('01182_observer_read_cells_request.gz', ReadCells.Request, 'cursor', 0),
    ('01199_observer_read_cells_response.gz', ReadCells.Response, 'done', False),
    ('01201_observer_read_measured_top_response.gz', ReadMeasuredTop.Response, 'status', 'STALE'),
    ('01202_observer_read_elevation_stats_v1_request.gz', ReadElevationStatsV1.Request, 'handle', 'foreign'),
    ('01203_observer_read_elevation_stats_v1_response.gz', ReadElevationStatsV1.Response, 'evidence_digest', '0'*64),
    ('01204_observer_release_request.gz', ReleaseSnapshot.Request, 'handle', 'foreign'),
    ('01205_observer_release_response.gz', ReleaseSnapshot.Response, 'status', 'BUSY'),
])
def test_credited_lease_is_fresh_complete_and_coherent(monkeypatch, box, capture, name, schema, field, value):
    folder, _ = box
    _, snapshot = capture
    rewrite(monkeypatch, folder, name, schema, lambda page: setattr(page, field, value))
    with pytest.raises(ValueError):
        snapshot()


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'reordered', 'late'])
def test_complete_record_order(monkeypatch, box, capture, fault):
    folder, _ = box
    _, snapshot = capture
    path = folder/'manifest.json'
    manifest = json.loads(path.read_bytes())
    records = manifest['records']
    if fault == 'missing':
        del records[1202:1204]
    elif fault == 'duplicate':
        records[1204:1204] = records[1202:1204]
    elif fault == 'late':
        records[1209:1209] = records[1202:1204]
    else:
        records[1180:1184] = records[1182:1184] + records[1180:1182]
    original = Path.read_bytes
    monkeypatch.setattr(Path, 'read_bytes', lambda p: json.dumps(manifest).encode() if p == path else original(p))
    reason = 'SATURATION_PAGE_REQUEST' if fault == 'reordered' else 'TOP_PAGE_ORDER'
    with pytest.raises(ValueError, match=reason):
        snapshot()


@pytest.mark.parametrize('fault', ['empty', 'one_matched_column', 'future'])
def test_rehashed_elevation_must_prove_exact_coverage(monkeypatch, box, capture, fault):
    folder, check = box
    config, snapshot = capture
    floor = config.descriptor()['floor_z']

    def alter(page):
        for i in ([858] if fault == 'one_matched_column' else range(len(page.valid))):
            if fault == 'future':
                if page.valid[i]:
                    page.last_stamp_ns[i] = page.identity.last_integrated_stamp_ns + 1
            else:
                page.valid[i] = False
                page.mean_z_container[i] = floor
                page.var_z_m2[i] = page.scan_count[i] = page.last_stamp_ns[i] = 0
        page.evidence_digest = judge.sha256(b''.join(struct.pack('<dqfI', *row) for row in zip(
            page.mean_z_container, page.last_stamp_ns, page.var_z_m2, page.scan_count)))

    rewrite(monkeypatch, folder, '01203_observer_read_elevation_stats_v1_response.gz',
            ReadElevationStatsV1.Response, alter)
    measured = snapshot()
    rewrite(monkeypatch, folder, '01214_settled_geometry_qualification.json.gz', None,
            lambda row: row['settled_top_estimate_container'].update(
                evidence_digest=measured.volume.elevation_evidence_digest))
    from luggage_planning.joint_operation.release_coverage import release_coverage

    authority = judge.PlacedGeometry.from_record(json.loads(measured.volume.cargo_geometry_json[0]))
    target = judge.Transform(authority.nominal_translation, authority.nominal_quaternion_xyzw)
    actual = release_coverage(measured.surface.record(), target, authority.geometry.nominal_dimensions_wdh,
        min_observed_ratio=.6, elevation_stats=measured.surface.confirmation()['elevation_stats_v1'])
    assert actual['matched_columns'] == (445 if fault == 'one_matched_column' else 0)
    assert actual['accepted'] is (fault == 'one_matched_column')
    with pytest.raises(ValueError, match='TOP_MEASURED_COVERAGE'):
        check()


def test_leg_four_interval_must_come_from_the_admitted_map(monkeypatch, box):
    folder, check = box
    rewrite(monkeypatch, folder, '00705_settled_box_admission.json.gz', None,
            lambda row: row['verdict'].update(predicted_settlement_interval_m=[0., .01]))
    with pytest.raises(ValueError, match='TOP_LEG4_PREDICTION'):
        check()
