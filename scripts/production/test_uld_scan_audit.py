"""Synthetic CDR controls for the offline ULD audit CLI."""
import copy
import gzip
import hashlib
import json
from pathlib import Path
import sqlite3
import subprocess
import sys

import numpy as np
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from luggage_msgs.srv import PrepareJointOperationV2, ValidateRouteV2
from moveit_msgs.msg import CollisionObject, PlanningScene
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from uld_occ_observer.msg import UpdateReceipt
from uld_occ_observer.srv import GetSnapshot, GetValidity, ReadCells, ReleaseSnapshot

from test_lidar_evidence import capture_validity, fixture, invoke


SCRIPT = Path(__file__).with_name('uld_scan_audit.py')


def _digest(raw):
    return hashlib.sha256(raw).hexdigest()


def _record(folder, records, name, value):
    raw = value if isinstance(value, bytes) else serialize_message(value)
    file = f'{len(records):04d}_{name}.cdr'
    (folder / file).write_bytes(raw)
    kind = 'raw_bytes' if isinstance(value, bytes) else type(value).__module__+'.'+type(value).__name__
    records.append(dict(file=file, bytes=len(raw), sha256=_digest(raw), ros_type=kind))


def _boundary(folder, rows, name, value):
    raw = value if isinstance(value, bytes) else serialize_message(value)
    file = f'{len(rows):04d}.cdr.gz'
    stored = gzip.compress(raw, mtime=0)
    (folder / file).write_bytes(stored)
    rows.append(dict(file=file, boundary=name, bytes=len(raw), sha256=_digest(raw),
                     stored_sha256=_digest(stored)))
    return raw


def _run_fixture(root, *, survey_only=False, prepare_success=True, fixture_id=False,
                 wrong_gain=False, slots=False, missing_tf=False,
                 missing_page=False, wrong_page_hash=False, interpolated_tf=False,
                 wide_tf=False, outside_tf=False, missing_receipt=False, missing_view=False,
                 stale_arrival=False, wrong_integration=False, same_observed=False,
                 repeated_map_revision=False, later_pickup_page=False,
                 no_integration=False, malformed_integration=False, prepare_retry=None, bad_validity=False,
                 diagnostic_release=None):
    fixture(root, prepare_retry or 'healthy')
    runtime = root / 'runtime/prepare'
    original = [json.loads(line) for line in (runtime / 'boundaries.jsonl').read_text().splitlines()]
    messages = {row['boundary']: gzip.decompress((runtime / row['file']).read_bytes())
                for row in original if row['boundary'].startswith('observer_')}
    lease = deserialize_message(messages['observer_get_snapshot_response'], GetSnapshot.Response)
    page_request = deserialize_message(messages['observer_read_cells_request'], ReadCells.Request)
    page = deserialize_message(messages['observer_read_cells_response'], ReadCells.Response)
    second_lease, second_page = copy.deepcopy(lease), copy.deepcopy(page)
    second_lease.identity.map_revision = 3
    second_lease.identity.observed_revision = 3
    second_lease.identity.last_integrated_stamp_ns = 3_000_000_000
    if repeated_map_revision:
        second_lease.identity.map_revision = 2
    if same_observed:
        second_lease.identity.observed_revision = lease.identity.observed_revision
    second_page.identity = copy.deepcopy(second_lease.identity)
    values = bytearray(second_page.states)
    unknown = values.index(0)
    values[unknown] = 1
    second_page.states = bytes(values)
    sources = bytearray(second_page.evidence_sources)
    sources[unknown] = 1
    second_page.evidence_sources = bytes(sources)
    third_lease, third_page = copy.deepcopy(second_lease), copy.deepcopy(second_page)
    third_lease.identity.map_revision = 4
    third_lease.identity.observed_revision = 4
    third_lease.identity.last_integrated_stamp_ns = 4_000_000_000
    if repeated_map_revision:
        third_lease.identity.map_revision = 2
    third_page.identity = copy.deepcopy(third_lease.identity)
    third_values = bytearray(third_page.states)
    third_unknown = third_values.index(0)
    third_values[third_unknown] = 1
    third_page.states = bytes(third_values)
    third_sources = bytearray(third_page.evidence_sources)
    third_sources[third_unknown] = 1
    third_page.evidence_sources = bytes(third_sources)

    bag = root / 'sensor_window/window.db3'
    with sqlite3.connect(bag) as db:
        original_bag = db.execute('SELECT topic_id,data FROM messages').fetchall()
        for second, identity in ((3, second_lease.identity), (4, third_lease.identity)):
            for topic_id, data in original_bag:
                if topic_id == 4:
                    if missing_receipt and second == 3:
                        continue
                    message = deserialize_message(data, UpdateReceipt)
                    message.identity = copy.deepcopy(identity)
                    message.input_stamp_ns = second * 10**9
                    message.observation_id = str(message.input_stamp_ns)
                else:
                    message = deserialize_message(data, PointCloud2)
                    message.header.stamp = Time(sec=second)
                db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                           (topic_id, second * 10**9 + topic_id, serialize_message(message)))
        db.execute("INSERT INTO topics VALUES(5,'/tf','tf2_msgs/msg/TFMessage')")
        tf_seconds = (() if missing_tf else
                      (2.95, 3.05, 3.95, 4.05) if interpolated_tf else
                      (2.90, 2.95, 3.90, 3.95) if outside_tf else
                      (2.5, 3.5, 3.5, 4.5) if wide_tf else (3, 4))
        for second in tf_seconds:
            chain = TFMessage(transforms=[TransformStamped() for _ in range(6)])
            for index, transform in enumerate(chain.transforms, 1):
                transform.header.frame_id = 'elfin_base' if index == 1 else f'elfin_link{index - 1}'
                transform.child_frame_id = f'elfin_link{index}'
                ns = round(second * 10**9)
                transform.header.stamp = Time(sec=ns // 10**9, nanosec=ns % 10**9)
                transform.transform.rotation.w = 1.0
            db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                       (5, round(second * 10**9), serialize_message(chain)))

    def integration(identity, second):
        return dict(arrival_stamp_ns=second * 10**9 - (0 if stale_arrival else 500_000_000),
                    input_stamp_ns=second * 10**9, sensor_id='livox',
                    observation_id=str(second * 10**9), observed_revision=identity.observed_revision,
                    map_revision=identity.map_revision + (1 if wrong_integration else 0),
                    receipt_map_revision=identity.map_revision,
                    last_integrated_stamp_ns=identity.last_integrated_stamp_ns,
                    config_digest=identity.config_digest, geometry_hash=identity.geometry_hash,
                    epoch=str(identity.epoch), receipt_status='INTEGRATED')

    driver = root / 'driver'
    driver.mkdir()
    records = []
    for name, value in [('observer_get_snapshot_response', lease),
                        ('observer_read_cells_request', page_request),
                        ('observer_read_cells_response', page)]:
        _record(driver, records, name, value)
    current = capture_validity(lease)
    if bad_validity:
        current.config_digest = 'd'*64
    _record(driver, records, 'entry_survey_capture_validity_request', GetValidity.Request())
    _record(driver, records, 'entry_survey_capture_validity_response', current)
    initial = dict(stage='initial', coverage=dict(source=dict(epoch='1', map_revision=2,
        geometry_hash=lease.identity.geometry_hash, config_digest=lease.identity.config_digest),
        unconfirmed_count=values.count(0) + 1))
    _record(driver, records, 'entry_survey.json', json.dumps(initial).encode())
    for name, value in [('observer_get_snapshot_response', second_lease),
                        ('observer_read_cells_request', page_request),
                        ('observer_read_cells_response', second_page)]:
        if missing_page and name == 'observer_read_cells_response':
            continue
        _record(driver, records, name, value)
        if wrong_page_hash and name == 'observer_read_cells_response':
            records[-1]['sha256'] = '0' * 64
    after = copy.deepcopy(initial)
    after['stage'] = 'after_view'
    after['coverage']['source']['map_revision'] = second_lease.identity.map_revision
    after['coverage']['unconfirmed_count'] -= 1
    _record(driver, records, 'entry_survey.json', json.dumps(after).encode())
    if not missing_view:
        first_result = dict(stage='view_result',
            view='synthetic-view', result='observed', actual_newly_confirmed=2 if wrong_gain else 1,
            integration=integration(second_lease.identity, 3))
        if no_integration:
            first_result.pop('integration')
        if malformed_integration:
            first_result['integration'] = []
        _record(driver, records, 'entry_survey.json', json.dumps(first_result).encode())
    for name, value in [('observer_get_snapshot_response', third_lease),
                        ('observer_read_cells_request', page_request),
                        ('observer_read_cells_response', third_page)]:
        _record(driver, records, name, value)
    if diagnostic_release:
        _record(driver, records, 'observer_release_request', ReleaseSnapshot.Request(handle=third_lease.handle))
        _record(driver, records, 'failure_map_receipt', b'{"purpose":"diagnostic_only"}')
        _record(driver, records, 'failure_lidar_status', String(data='synthetic'))
        if diagnostic_release != 'missing':
            _record(driver, records, 'observer_release_response', ReleaseSnapshot.Response(status=diagnostic_release))
    final = copy.deepcopy(after)
    final['coverage']['source']['map_revision'] = third_lease.identity.map_revision
    final['coverage']['unconfirmed_count'] -= 1
    _record(driver, records, 'entry_survey.json', json.dumps(final).encode())
    if not missing_view:
        _record(driver, records, 'entry_survey.json', json.dumps(dict(stage='view_result',
            view='synthetic-view-two', result='observed', actual_newly_confirmed=1,
            integration=integration(third_lease.identity, 4))).encode())
    complete = copy.deepcopy(final)
    complete.update(stage='complete', survey_completed=True)
    _record(driver, records, 'entry_survey.json', json.dumps(complete).encode())
    if later_pickup_page:
        for name, value in [('observer_get_snapshot_response', third_lease),
                            ('observer_read_cells_request', page_request),
                            ('observer_read_cells_response', third_page)]:
            _record(driver, records, name, value)

    if not survey_only:
        prepare = PrepareJointOperationV2.Request(request_id='synthetic-prepare',
            expected_map_epoch='1', expected_map_revision=2, geometry_hash=lease.identity.geometry_hash)
        if slots:
            from luggage_msgs.msg import PoseContractV2
            prepare.slots = [PoseContractV2()]
        _record(driver, records, 'prepare_request', prepare)
        rows = []
        _boundary(runtime, rows, 'prepare_request', prepare)
        for row in original:
            name = row['boundary']
            if name.startswith(('observer_', 'read_cargo_geometry_', 'observed_only_capture_validity_',
                                'entry_survey_capture_validity_')):
                _boundary(runtime, rows, name, gzip.decompress((runtime / row['file']).read_bytes()))
        if prepare_success:
            scene = PlanningScene()
            scene.world.collision_objects = [CollisionObject(id='stack14_Box' if fixture_id else 'placement-prior-occ-voxel-1')]
            validate_request = ValidateRouteV2.Request(request_id='synthetic-cert',
                route_digest='route', scene_digest='scene', load_state_scenes=[scene, scene, scene])
            validate_response = ValidateRouteV2.Response(request_id='synthetic-cert',
                route_digest='route', scene_digest='scene', all_valid=True)
            _boundary(runtime, rows, 'local_bound_prefilter_scene', scene)
            request_raw = _boundary(runtime, rows, 'certification_request', validate_request)
            response_raw = _boundary(runtime, rows, 'certification_response', validate_response)
            certificate_id = _digest(request_raw + response_raw)
            response = PrepareJointOperationV2.Response(success=True)
            response.plan.request_id = prepare.request_id
            response.plan.map_revision = prepare.expected_map_revision
            response.plan.geometry_hash = prepare.geometry_hash
            response.plan.certificate_id = certificate_id
        else:
            response = PrepareJointOperationV2.Response(success=False, reason='SYNTHETIC_NO_CANDIDATE')
        _boundary(runtime, rows, 'prepare_response', response)
        (runtime / 'boundaries.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
    else:
        (runtime / 'boundaries.jsonl').unlink()
    (driver / 'manifest.json').write_text(json.dumps(dict(records=records)))


def _invoke(root, output):
    completed = subprocess.run([sys.executable, str(SCRIPT), '--run', str(root),
        '--output', str(output)], capture_output=True, text=True, timeout=30)
    return completed, json.loads((output / 'report.json').read_text())


@pytest.mark.parametrize('status', ['OK', 'ERROR', 'missing'])
def test_diagnostic_receipt_can_precede_but_never_replace_release_ack(tmp_path, status):
    run = tmp_path / 'run'
    _run_fixture(run, diagnostic_release=status)
    lidar = invoke(dict(run=str(run)), tmp_path, consumer='entry-survey')
    audit = _invoke(run, tmp_path / 'out')
    for process, report in (lidar, audit):
        assert process.returncode == (0 if status == 'OK' else 1)
        assert report['verdict'] == ('PASS' if status == 'OK' else 'FAIL')
        assert report['reasons'] == ([] if status == 'OK' else ['OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'])
    assert len(list((tmp_path / 'out').glob('survey_*.npz'))) == (3 if status == 'OK' else 0)


@pytest.mark.parametrize('condition,expected,reason', [
    ({}, 'PASS', None),
    ({'prepare_retry': 'retry_recovered'}, 'PASS', None),
    ({'bad_validity': True}, 'FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ({'prepare_retry': 'retry_final_probe_ok'}, 'PASS', None),
    ({'prepare_retry': 'retry_sensor_count'}, 'FAIL', 'OBSERVER_SURFACE_VOLUME_DISAGREEMENT'),
    ({'prepare_retry': 'retry_empty_count'}, 'FAIL', 'OBSERVER_SURFACE_PAGE_SHAPE'),
    ({'prepare_retry': 'single_plausible_count'}, 'FAIL', 'OBSERVER_SURFACE_VOLUME_DISAGREEMENT'),
    *[({'prepare_retry': 'retry_'+damage}, 'FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
      for damage in ('clock', 'same_handle', 'bad_expiry_payload', 'missing_final_release',
                     'final_probe_epoch', 'final_probe_state', 'final_probe_generation', 'final_probe_config_digest')],
    ({'prepare_retry': 'retry_cargo_identity'}, 'FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ({'prepare_retry': 'retry_surface_conflict'}, 'FAIL', 'OBSERVER_SURFACE_VOLUME_DISAGREEMENT'),
    ({'prepare_retry': 'retry_measured_top_expired'}, 'FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ({'prepare_retry': 'retry_elevation_stats_v1_failed'}, 'FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ({'prepare_retry': 'retry_failed_final_release'}, 'FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ({'survey_only': True}, 'not_evaluated', 'NO_FIRST_PREPARE_REQUEST'),
    ({'prepare_success': False}, 'not_evaluated', 'SYNTHETIC_NO_CANDIDATE'),
    ({'fixture_id': True}, 'FAIL', 'SIM_FIXTURE_SCENE_OBJECTS'),
    ({'wrong_gain': True}, 'FAIL', 'SURVEY_VIEW_GAIN_OR_REVISION_MISMATCH'),
    ({'slots': True}, 'FAIL', 'PREPARE_EXTERNAL_SLOTS'),
    ({'interpolated_tf': True}, 'PASS', None),
    ({'repeated_map_revision': True}, 'PASS', None),
    ({'later_pickup_page': True}, 'PASS', None),
    ({'missing_tf': True}, 'not_evaluated', 'NO_BOUNDED_ARM_TF2_FOR_VIEW'),
    ({'wide_tf': True}, 'not_evaluated', 'NO_BOUNDED_ARM_TF2_FOR_VIEW'),
    ({'outside_tf': True}, 'not_evaluated', 'NO_BOUNDED_ARM_TF2_FOR_VIEW'),
    ({'no_integration': True}, 'not_evaluated', 'NO_VIEW_INTEGRATION_CLAIM'),
    ({'malformed_integration': True}, 'FAIL', 'SURVEY_VIEW_INTEGRATION_INCOMPLETE'),
    ({'missing_view': True}, 'not_evaluated', 'NO_SURVEY_VIEWS'),
    ({'missing_receipt': True}, 'FAIL', 'SURVEY_VIEW_INTEGRATED_RECEIPT_MISSING'),
    ({'stale_arrival': True}, 'FAIL', 'SURVEY_VIEW_INTEGRATION_MISMATCH'),
    ({'wrong_integration': True}, 'FAIL', 'SURVEY_VIEW_INTEGRATION_MISMATCH'),
    ({'same_observed': True}, 'FAIL', 'SURVEY_VIEW_GAIN_OR_REVISION_MISMATCH'),
    ({'missing_page': True}, 'FAIL', 'UNPAIRED_MAP_REQUEST'),
    ({'wrong_page_hash': True}, 'FAIL', 'BOUNDARY_STORED_HASH_MISMATCH'),
])
def test_offline_audit_contract(tmp_path, condition, expected, reason):
    run = tmp_path / 'run'
    _run_fixture(run, **condition)
    completed, report = _invoke(run, tmp_path / 'out')
    assert report['verdict'] == expected, (completed.stderr, report['reasons'])
    assert (completed.returncode == 0) == (expected == 'PASS')
    if reason:
        assert any(reason in item for item in report['reasons'])
    if condition.get('bad_validity'):
        assert not list((tmp_path / 'out').glob('survey_*.npz'))
    if condition.get('prepare_retry') and expected == 'FAIL':
        assert not list((tmp_path / 'out').glob('prepare_*.npz'))
    if expected == 'PASS':
        assert report['survey']['views'][0]['lidar_join']['samples'] == 1
        assert all(view['arm_tf2']['matches'] == 1 for view in report['survey']['views'])
        if condition.get('later_pickup_page'):
            assert len(report['survey']['maps']) == 3
        assert report['prepare']['slots'] == 0
        assert report['route']['issued']['certificate_id'] == report['prepare']['plan']['certificate_id']
        assert _digest((tmp_path / 'out' / report['prepare']['map']['array']).read_bytes()) == report['prepare']['map']['array_sha256']
        with np.load(tmp_path / 'out' / report['survey']['views'][0]['map_array']) as grid:
            assert set(np.unique(grid['states'])) <= {0, 1, 2}
            assert not np.any((~grid['active']) & (grid['states'] == 1))


def test_output_must_be_fresh_and_outside_run(tmp_path):
    run = tmp_path / 'run'
    _run_fixture(run)
    for output in (run / 'new', tmp_path / 'existing'):
        if output.name == 'existing':
            output.mkdir()
        completed = subprocess.run([sys.executable, str(SCRIPT), '--run', str(run),
            '--output', str(output)], capture_output=True, text=True, timeout=10)
        assert completed.returncode != 0
        assert not (output / 'report.json').exists()
