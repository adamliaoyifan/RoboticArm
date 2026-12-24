"""Actual CDR/sqlite controls through the official read-only evidence CLI.

Factories are explicitly synthetic controls, never observed production facts.
Run this file with --write-controls DIRECTORY to retain the same matrix.
"""
import argparse
import copy
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import sqlite3
import struct
import subprocess
import sys

import pytest
import yaml

SCRIPTS = Path(__file__).parent.resolve()
CASES = {
    'healthy': ('PASS', None),
    'native_caller_deadline': ('PASS', None),
    'native_caller_transport': ('PASS', None),
    'native_response_terminal': ('PASS', None),
    'native_terminal_identity': ('FAIL', 'NATIVE_TERMINAL_IDENTITY_MISMATCH'),
    'native_terminal_hash': ('FAIL', 'NATIVE_TERMINAL_IDENTITY_MISMATCH'),
    'native_terminal_time': ('FAIL', 'NATIVE_TERMINAL_TIMING_INVALID'),
    'native_terminal_received': ('FAIL', 'NATIVE_TERMINAL_RESPONSE_MISMATCH'),
    'native_terminal_reason': ('FAIL', 'NATIVE_TERMINAL_REASON_INVALID'),
    'native_missing_terminal': ('not_evaluated', 'NATIVE_RESPONSE_MISSING'),
    'any_height_trap': ('PASS', None),
    'unknown_fragmentation': ('PASS', None),
    'snapshot_duplicate': ('PASS', None),
    'missing_raw': ('not_evaluated', 'NO_RAW_SAMPLES'),
    'missing_settled': ('not_evaluated', 'NO_SETTLED_SAMPLES'),
    'missing_mask': ('not_evaluated', 'NO_MASKED_SAMPLES'),
    'missing_receipt': ('not_evaluated', 'NO_RECEIPTS_SAMPLES'),
    'wrong_stamp': ('not_evaluated', 'ACQUISITION_CHAIN_MISSING_RAW_SETTLED_MASKED'),
    'wrong_observation_id': ('not_evaluated', 'RECEIPT_OBSERVATION_ID_MISMATCH'),
    'wrong_frame': ('FAIL', 'CLOUD_FRAME_MISMATCH: masked'),
    'wrong_identity': ('not_evaluated', 'NO_USABLE_MAP_MATCHING_LIDAR_RECEIPT'),
    'no_in_domain': ('not_evaluated', 'NO_ADMITTED_IN_DOMAIN_LIDAR_EVIDENCE'),
    'invalid_validity': ('FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    'declared_provenance': ('FAIL', 'MAP_NOT_OBSERVED_ONLY'),
    'cell_declared_provenance': ('FAIL', 'OBSERVED_ONLY_PROVENANCE_MISMATCH'),
    'missing_page': ('not_evaluated', 'MAP_PAGES_INCOMPLETE'),
    'wrong_page_identity': ('FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    'retry_recovered': ('PASS', None),
    'retry_unrecovered': ('FAIL', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    'raw_hash': ('FAIL', 'BOUNDARY_RAW_HASH_OR_SIZE_MISMATCH'),
    'native_identity': ('FAIL', 'NATIVE_IDENTITY_MISMATCH'),
    'no_scan': ('not_evaluated', 'NO_RAW_SAMPLES'),
    'outside_scope': ('not_evaluated', 'NO_RAW_SAMPLES'),
}


def capture_validity(lease):
    from uld_occ_observer.srv import GetValidity
    return GetValidity.Response(state='VALID', epoch=lease.identity.epoch,
        generation=lease.validity.generation, geometry_hash=lease.identity.geometry_hash,
        config_digest=lease.identity.config_digest, clock_domain=lease.identity.clock_domain)


def retry_chain(lease, request, page, damage, config):
    """Three discarded pages, expiry on page four, then an independent read."""
    from uld_occ_observer.srv import (GetSnapshot, GetValidity, ReadCells, ReleaseSnapshot,
        ReadCargoGeometry, ReadSurface, ReadMeasuredTop, ReadElevationStatsV1)

    query = GetSnapshot.Request(expected_epoch=lease.identity.epoch, max_age_ms=1000)
    old = copy.deepcopy(lease)
    old.handle = 'expired'
    old.identity.map_revision -= 1
    if damage.endswith('_rollback'):
        old.identity.map_revision = 7
    messages = [('observer_get_snapshot_request', query), ('observer_get_snapshot_response', old)]
    for cursor in range(4):
        prefix = copy.deepcopy(request)
        prefix.handle, prefix.limit, prefix.cursor = old.handle, 1, cursor
        response = ReadCells.Response(status='INVALID_OR_EXPIRED_HANDLE')
        if cursor < 3:
            response = ReadCells.Response(status='OK', identity=old.identity, validity=old.validity,
                states=bytes([2]), log_odds=[1.], evidence_sources=bytes([1]), next_cursor=cursor+1)
        messages.extend([('observer_read_cells_request', prefix), ('observer_read_cells_response', response)])
    if damage == 'retry_bad_expiry_epoch':
        response.identity.epoch = 42
    if damage == 'retry_bad_expiry_generation':
        response.validity = copy.deepcopy(old.validity)
        response.validity.generation += 1
    if damage == 'retry_bad_expiry_state':
        response.validity = copy.deepcopy(old.validity)
        response.validity.state = 'INVALID'
    if damage == 'retry_bad_expiry_done':
        response.done = True
    if damage == 'retry_bad_expiry_payload':
        response.states = bytes([1])
    if damage == 'retry_bad_expiry_cursor':
        response.next_cursor = 3
    if damage == 'retry_malformed_expiry':
        response.identity.epoch = 42
        response.validity.state = 'INVALID'
        response.next_cursor = 3
    if damage == 'retry_original_top_expired':
        first_request, first_page = copy.deepcopy(request), copy.deepcopy(page)
        first_request.handle, first_page.identity = old.handle, old.identity
        messages[2:] = [
            ('observer_read_cells_request', first_request), ('observer_read_cells_response', first_page),
            ('observer_read_measured_top_request', ReadMeasuredTop.Request(handle=old.handle, limit=65536)),
            ('observer_read_measured_top_response', ReadMeasuredTop.Response(status='INVALID_OR_EXPIRED_HANDLE'))]
    messages.extend([
        ('observer_release_request', ReleaseSnapshot.Request(handle=old.handle)),
        ('observer_release_response', ReleaseSnapshot.Response(status='OK'))])
    if damage == 'retry_unrecovered':
        return messages
    if damage == 'retry_wrong_release':
        messages[-2][1].handle = 'other'
    if damage == 'retry_failed_release':
        messages[-1][1].status = 'ERROR'
    if damage == 'retry_interrupted_release':
        messages.insert(-1, ('failure_map_receipt', b'{}'))
    if damage == 'retry_strict':
        messages.insert(-1, ('entry_survey_validity_request', GetValidity.Request()))
        messages.append(('entry_survey_validity_response', capture_validity(lease)))
    if damage == 'retry_diagnostic':
        messages.append(('entry_survey.json', b'{"stage":"failed"}'))
    if damage == 'retry_changed_policy':
        query = copy.deepcopy(query)
        query.allow_stale = True
    for status in ('STALE', 'SNAPSHOT_PRESSURE'):
        if damage.startswith('retry_'+status):
            for _ in range(2):
                messages.extend([('observer_get_snapshot_request', query),
                    ('observer_get_snapshot_response', GetSnapshot.Response(
                        status=status, validity=old.validity))])
            if damage.endswith('_exhausted'):
                # A second expiry cannot be rescued by another complete lease.
                second = copy.deepcopy(lease)
                second.handle = 'also-expired'
                messages.extend([
                    ('observer_get_snapshot_request', query), ('observer_get_snapshot_response', second),
                    ('read_cargo_geometry_request', ReadCargoGeometry.Request(handle=second.handle)),
                    ('read_cargo_geometry_response', ReadCargoGeometry.Response(status='INVALID_OR_EXPIRED_HANDLE')),
                    ('observer_release_request', ReleaseSnapshot.Request(handle=second.handle)),
                    ('observer_release_response', ReleaseSnapshot.Response(status='OK'))])
    if damage == 'retry_clock':
        old.age_ns, lease.age_ns = 900_000_000, 10_000_000
    if damage == 'retry_same_handle':
        lease.handle = request.handle = old.handle
    if damage == 'retry_stale':
        lease.stale = True
    if damage == 'retry_exact':
        query.exact_revision = True
    if damage == 'retry_new_epoch':
        lease.identity.epoch = page.identity.epoch = page.validity.epoch = 2
    if damage == 'retry_new_generation':
        lease.validity.generation = page.validity.generation = 2
    if damage == 'retry_page_identity':
        page.identity.map_revision += 1
    if damage == 'retry_missing_sources':
        page.evidence_sources = b''
    if damage == 'retry_missing_log_odds':
        page.log_odds = []
    if damage == 'retry_splice':
        request.cursor = 3
    if damage == 'retry_twice':
        page = ReadCells.Response(status='INVALID_OR_EXPIRED_HANDLE')
    if damage.startswith('single_'):
        messages = []
    messages.extend([('observer_get_snapshot_request', query), ('observer_get_snapshot_response', lease)])

    def read(name, service, **fields):
        if damage == 'retry_missing_'+name:
            return
        prefix = 'read_cargo_geometry' if name == 'cargo' else 'observer_read_'+name
        args = {} if name == 'cargo' else dict(cursor=0, limit=65536)
        query = service.Request(handle=lease.handle, **args)
        if name != 'cargo':
            fields.update(next_cursor=4, done=True)
        reply = service.Response(status='OK', identity=copy.deepcopy(lease.identity),
                                 validity=copy.deepcopy(lease.validity), **fields)
        if damage == 'retry_'+name+'_identity':
            reply.identity.map_revision += 1
        if damage == 'retry_'+name+'_generation':
            reply.validity.generation += 1
        if damage == 'retry_'+name+'_handle':
            query.handle = old.handle
        if damage == 'retry_'+name+'_expired':
            reply = service.Response(status='INVALID_OR_EXPIRED_HANDLE')
        if damage == 'retry_'+name+'_failed':
            reply.status = 'INVALIDATED'
        messages.extend([(prefix+'_request', query), (prefix+'_response', reply)])

    nz = config.dimensions_xyz[2]
    read('cargo', ReadCargoGeometry,
         sensor_free_indices_under_cargo=[0] if damage == 'retry_cargo_conflict' else [])
    counts = [nz, 1, nz-1, 0]
    sensor_counts = {'sensor_count': [999]*4, 'empty_count': [],
                     'plausible_count': [nz-1, 1, nz-1, 0]}.get(damage.split('_', 1)[1], counts)
    read('surface', ReadSurface, x=[0, 1, 0, 1], y=[0, 0, 1, 1],
         active_count=[nz, nz, nz-1, nz], sensor_known_count=sensor_counts,
         known_count=[0]*4 if damage == 'retry_surface_conflict' else counts,
         has_occupied=[False]*4, top_z=[0.]*4)
    messages.append(('observer_read_cells_request', request))
    if damage == 'retry_incomplete':
        return messages
    messages.append(('observer_read_cells_response', page))
    if config.measured_top:
        read('measured_top', ReadMeasuredTop, has_measured_top=[False]*4, measured_top_z=[0.]*4)
    if config.elevation_stats.enabled:
        floor = config.descriptor()['floor_z']
        digest = hashlib.sha256(struct.pack('<dqfI', floor, 0, 0., 0)*4).hexdigest()
        read('elevation_stats_v1', ReadElevationStatsV1, evidence_digest=digest, valid=[False]*4,
             mean_z_container=[floor]*4, var_z_m2=[0.]*4, scan_count=[0]*4, last_stamp_ns=[0]*4)
    messages.append(('observer_release_request', ReleaseSnapshot.Request(
        handle=old.handle if damage == 'retry_wrong_final_release' else lease.handle)))
    if damage == 'single_scene_interleaved':
        messages.append(('scene_request', b''))
    if damage == 'retry_interrupted_final_release':
        messages.append(('failure_map_receipt', b'{}'))
    if damage == 'retry_release_interleaved':
        messages.append(('observed_only_capture_validity_request', GetValidity.Request()))
    if damage != 'retry_missing_final_release':
        messages.append(('observer_release_response', ReleaseSnapshot.Response(
            status='ERROR' if damage == 'retry_failed_final_release' else 'OK')))
    if damage == 'retry_release_interleaved':
        messages.append(('observed_only_capture_validity_response', capture_validity(lease)))
    if '_final_probe_' in damage:
        stage = 'entry_survey_capture_validity' if damage.startswith('single_') else 'observed_only_capture_validity'
        current = capture_validity(lease)
        field = damage.split('_final_probe_')[1]
        if field not in ('ok', 'missing', 'before_ack'):
            setattr(current, field, dict(epoch=2, generation=2, state='INVALID', config_digest='c'*64,
                                         geometry_hash='a'*64, clock_domain='system')[field])
        messages.append((stage+'_request', GetValidity.Request()))
        if field != 'missing':
            messages.append((stage+'_response', current))
        if field == 'before_ack':
            messages.append(messages.pop(-3))
    return messages


def fixture(run, damage='healthy'):
    run = Path(run).resolve()
    from rclpy.serialization import serialize_message
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from uld_occ_observer.msg import UpdateReceipt, SnapshotIdentity, ValidityStamp
    from uld_occ_observer.srv import GetSnapshot, ReadCells
    from luggage_msgs.srv import CheckGraspLocalPaths
    from moveit_msgs.msg import CollisionObject
    from luggage_description.container_geometry import normalize_descriptor
    from luggage_mapping.observer import ObserverConfiguration
    from lidar_evidence import TOPICS
    owner = run/'runtime/map_owner/synthetic'
    owner.mkdir(parents=True)
    geometry = normalize_descriptor(dict(length=.02, width=.02, floor_z=.53, ceiling_z=.58)).descriptor()
    canonical = json.dumps(geometry, separators=(',', ':'), sort_keys=True)
    (owner/'geometry.yaml').write_text(yaml.safe_dump(dict(schema='uld_geometry_export_v1',
        descriptor_json=canonical, descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest())))
    settings = dict(resolution_m=.01, depth_z_min_m=.1, depth_z_max_m=8., clock_domain='ros')
    if damage.startswith('retry_') and damage not in ('retry_basic', 'retry_missing_sources', 'retry_missing_log_odds'):
        settings.update(lidar_ray_policy='bounded_surface', elevation_stats=dict(enabled=True))
    (owner/'observer.yaml').write_text(yaml.safe_dump(settings))
    if damage == 'healthy_structure':
        from luggage_description.container_structure import ContainerStructure, project_structure
        model = ContainerStructure.from_record(dict(schema='uld_structure_v1', frame_id='container_link',
            length_unit='m', container_instance_id='synthetic-only', geometry_hash=geometry['geometry_hash'],
            source_kind='metrology', source_sha256='d'*64,
            boxes=[dict(name='rib', center_container=[-.005, -.005, .535], dimensions=[.002]*3,
                        quaternion_xyzw=[0, 0, 0, 1], uncertainty_m=0.)]))
        projection = owner/'structure.json'
        projection.write_text(json.dumps(project_structure(model, geometry, .01)))
        raw_config = yaml.safe_load((owner/'observer.yaml').read_text())
        raw_config.update(structure_file='structure.json',
                          structure_sha256=hashlib.sha256(projection.read_bytes()).hexdigest())
        (owner/'observer.yaml').write_text(yaml.safe_dump(raw_config))
    config = ObserverConfiguration.load(owner/'geometry.yaml', owner/'observer.yaml')
    nx, ny, nz = config.dimensions_xyz
    assert (nx, ny) == (2, 2) and nz >= 5
    (run/'runtime/launch.json').write_text(json.dumps(dict(map_owner=dict(backend='observer',
        geometry_file=str(owner/'geometry.yaml'), config_file=str(owner/'observer.yaml')))))
    (run/'manifest.json').write_text(json.dumps(dict(outcome='SYNTHETIC_CONTROL_ONLY')))
    stamp = 2_000_000_000
    identity = SnapshotIdentity(epoch=1, map_revision=2, observed_revision=2,
        last_integrated_stamp_ns=stamp, geometry_hash=geometry['geometry_hash'],
        config_digest=config.config_digest, clock_domain='ros')
    if damage == 'declared_provenance':
        identity.initialization_id = 'synthetic-declaration'
    if damage == 'healthy_prior':
        identity.verified_empty_sha256 = 'c'*64
    cloud = PointCloud2(header=__import__('std_msgs.msg', fromlist=['Header']).Header(
        stamp=Time(sec=2), frame_id='livox_frame'), height=1, width=1, point_step=12,
        row_step=12, fields=[PointField(name=name, offset=i*4, datatype=7, count=1)
        for i, name in enumerate(('x', 'y', 'z'))], data=struct.pack('<fff', .1, .2, .3))
    receipt = UpdateReceipt(status='INTEGRATED', sensor_id='livox', observation_id=str(stamp),
        input_stamp_ns=stamp, identity=copy.deepcopy(identity), raw_points=1, accepted_points=1, free_keys=1)
    if damage == 'wrong_stamp':
        receipt.input_stamp_ns += 1
        receipt.observation_id = str(receipt.input_stamp_ns)
    elif damage == 'wrong_observation_id':
        receipt.observation_id = 'wrong'
    elif damage == 'wrong_identity':
        receipt.identity.epoch = 8
    elif damage == 'no_in_domain':
        receipt.free_keys = 0
    bag = run/'sensor_window/window.db3'
    bag.parent.mkdir()
    with sqlite3.connect(bag) as db:
        db.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT);'
                        'CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);')
        for i, (stage, topic) in enumerate(TOPICS.items(), 1):
            if damage == 'no_scan' or (damage == 'missing_'+stage) or (damage == 'missing_receipt' and stage == 'receipts') or (damage == 'missing_mask' and stage == 'masked'):
                continue
            db.execute('INSERT INTO topics VALUES(?,?,?)', (i, topic,
                'uld_occ_observer/msg/UpdateReceipt' if stage == 'receipts' else 'sensor_msgs/msg/PointCloud2'))
            message = receipt if stage == 'receipts' else copy.deepcopy(cloud)
            if damage == 'wrong_frame' and stage == 'masked':
                message.header.frame_id = 'wrong_frame'
            db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                (i, stamp+i, serialize_message(message)))
    if damage == 'snapshot_duplicate':
        shutil.copyfile(bag, bag.with_name('second_snapshot.db3'))
    validity = ValidityStamp(state='VALID', generation=1, epoch=1)
    if damage == 'invalid_validity':
        validity.state = 'RESETTING'
    lease = GetSnapshot.Response(status='OK', handle='synthetic-lease', identity=identity, validity=validity)
    # x-fastest: column 0 fully free, column 1 free only at one height,
    # column 2 has inactive top and free remaining active cells, column 3 unknown.
    states = bytearray([1, 0, 1, 0] * nz)
    states[1] = 1
    states[(nz-1)*4+2] = 3
    if damage == 'unknown_fragmentation':
        for iz in range(nz):
            states[iz*4+3] = 0 if iz % 2 == 0 else 1
    sources = [1 if value in (1, 2) else 0 for value in states]
    if damage == 'cell_declared_provenance':
        sources[0] = 2
    if damage in ('healthy_prior', 'missing_authority'):
        sources[0] = 4
    if damage in ('healthy_structure', 'missing_structure'):
        states[0], sources[0] = 2, 3
    request = ReadCells.Request(handle=lease.handle, begin=[0, 0, 0], end=[nx, ny, nz],
        cursor=0, limit=65536)
    page = ReadCells.Response(status='OK', identity=copy.deepcopy(identity), validity=validity,
        states=bytes(states), log_odds=[0.] * len(states), evidence_sources=bytes(sources),
        next_cursor=len(states), done=True)
    if damage == 'wrong_page_identity':
        page.identity.map_revision += 1
    native = CheckGraspLocalPaths.Request(request_id='synthetic-request', snapshot_id='synthetic-snapshot',
        model_sha256='a'*64, budget_s=10.)
    native.scene.world.collision_objects = [CollisionObject(id='occ-voxel-0'), CollisionObject(id='structure')]
    response = CheckGraspLocalPaths.Response(request_id=native.request_id, snapshot_id=native.snapshot_id,
        model_sha256=native.model_sha256, elapsed_s=.5, complete=True, reason='SYNTHETIC_REFUSAL',
        diagnostics_json=json.dumps(dict(ik_attempts=2, collision_checks=5, collision_rejections=1,
            phase_counts={'synthetic.checks': 5})))
    if damage == 'native_identity':
        response.snapshot_id = 'wrong'
    directory = run/'runtime/prepare'
    directory.mkdir()
    messages = [('observer_get_snapshot_response', lease), ('observer_read_cells_request', request)]
    if damage != 'missing_page':
        messages.append(('observer_read_cells_response', page))
    if damage.startswith(('retry_', 'single_')):
        messages = retry_chain(lease, request, page, damage, config)
    native_raw = serialize_message(native)
    messages.append(('local_request', native_raw))
    terminal_case = damage.startswith('native_terminal_') or damage in (
        'native_caller_deadline', 'native_caller_transport', 'native_response_terminal')
    received = not terminal_case or damage == 'native_response_terminal'
    if received and damage != 'native_missing_terminal':
        messages.append(('local_response', response))
    if terminal_case:
        began = 4_000_000_000
        terminal = dict(request_id=native.request_id, snapshot_id=native.snapshot_id,
            model_sha256=native.model_sha256, request_sha256=hashlib.sha256(native_raw).hexdigest(),
            start_monotonic_ns=began, end_monotonic_ns=began+10**9,
            reason='LOCAL_PATH_TRANSPORT_ERROR:RuntimeError' if damage == 'native_caller_transport' else
                   'SYNTHETIC_REFUSAL' if received else 'CANCELLED_OR_DEADLINE', response_received=received)
        if damage == 'native_terminal_identity': terminal['snapshot_id'] = 'other'
        if damage == 'native_terminal_hash': terminal['request_sha256'] = '0'*64
        if damage == 'native_terminal_time': terminal['end_monotonic_ns'] = began-1
        if damage == 'native_terminal_received': terminal['response_received'] = True
        if damage == 'native_terminal_reason': terminal['reason'] = 'LOCAL_PATHS_VALID'
        messages.append(('local_terminal', json.dumps(terminal).encode()))
    with (directory/'boundaries.jsonl').open('w') as journal:
        for i, (name, message) in enumerate(messages):
            raw = message if isinstance(message, bytes) else serialize_message(message)
            stored = gzip.compress(raw, mtime=0)
            filename = str(i)+'.cdr.gz'
            (directory/filename).write_bytes(stored)
            row = dict(file=filename, boundary=name, bytes=len(raw),
                stored_sha256=hashlib.sha256(stored).hexdigest(),
                sha256=hashlib.sha256(raw).hexdigest(), monotonic_ns=(i+1)*10**9)
            if damage == 'raw_hash' and i == 0:
                row['sha256'] = '0'*64
            journal.write(json.dumps(row)+'\n')
    options = dict(run=str(run.resolve()))
    if damage == 'outside_scope':
        options.update(start_stamp_ns=stamp+100, end_stamp_ns=stamp+200)
    return options


def make_run(path):
    """Healthy synthetic native CDR/bag fixture for parent-consumer controls."""
    fixture(Path(path))
    return Path(path)


def invoke(options, directory, *, consumer='prepare', allow_priors=False):
    config = directory/'invocation.json'
    config.write_text(json.dumps(options))
    output = directory/'report.json'
    command = [sys.executable, str(SCRIPTS/'lidar_evidence.py'), '--input', str(config), '--output', str(output),
               '--consumer', consumer]
    if allow_priors:
        command.append('--allow-priors')
    completed = subprocess.run(command, capture_output=True, text=True, timeout=20)
    assert output.exists(), completed.stderr
    return completed, json.loads(output.read_text())


def entry_fixture(run, damage='healthy'):
    options = fixture(run, damage)
    directory = Path(run)/'runtime/prepare'
    driver = Path(run)/'driver'
    driver.mkdir()
    records = []
    from uld_occ_observer import srv
    services = dict(observer_get_snapshot=srv.GetSnapshot, observer_release=srv.ReleaseSnapshot,
                    entry_survey_validity=srv.GetValidity, observed_only_capture_validity=srv.GetValidity,
                    entry_survey_capture_validity=srv.GetValidity,
                    read_cargo_geometry=srv.ReadCargoGeometry, observer_read_surface=srv.ReadSurface,
                    observer_read_cells=srv.ReadCells, observer_read_measured_top=srv.ReadMeasuredTop,
                    observer_read_elevation_stats_v1=srv.ReadElevationStatsV1)
    kinds = {name+'_'+part.lower(): service.__module__+'.'+getattr(service, part).__name__
             for name, service in services.items() for part in ('Request', 'Response')}
    kinds['entry_survey.json'] = 'raw_bytes'
    kinds['failure_map_receipt'] = 'raw_bytes'
    for row in map(json.loads, (directory/'boundaries.jsonl').read_text().splitlines()):
        name = row['boundary']
        if name not in kinds:
            continue
        raw = gzip.decompress((directory/row['file']).read_bytes())
        filename = str(len(records))+'_'+name+'.cdr'
        (driver/filename).write_bytes(raw)
        records.append(dict(file=filename, ros_type=kinds[name], bytes=len(raw), sha256=row['sha256']))
    if damage == 'wrong_type':
        records[0]['ros_type'] = 'raw_bytes'
    (driver/'manifest.json').write_text(json.dumps(dict(records=records, stages=[],
        outcome='ENTRY_SURVEY_COMPLETE', product='not_evaluated')))
    shutil.rmtree(directory)
    return options


@pytest.mark.parametrize('damage,reason', [('healthy', None), ('healthy_prior', None),
    ('retry_recovered', None), ('retry_strict', None),
    ('retry_unrecovered', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ('retry_diagnostic', 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'),
    ('healthy_structure', None), ('missing_structure', 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'),
    ('missing_authority', 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'),
    ('cell_declared_provenance', 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'),
    ('missing_raw', 'NO_RAW_SAMPLES'),
    ('wrong_identity', 'NO_USABLE_MAP_MATCHING_LIDAR_RECEIPT'),
    ('missing_page', 'MAP_PAGES_INCOMPLETE'), ('raw_hash', 'BOUNDARY_STORED_HASH_MISMATCH'),
    ('wrong_type', 'ENTRY_SURVEY_RECORD_TYPE_MISMATCH')])
def test_entry_survey_official_cli_requires_native_map_and_acquisition_chain(tmp_path, damage, reason):
    options = entry_fixture(tmp_path/'run', damage)
    completed, report = invoke(options, tmp_path, consumer='entry-survey')
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=completed.args,
        exit_code=completed.returncode, stdout=completed.stdout, stderr=completed.stderr)))
    assert completed.returncode == (0 if reason is None else 1), report
    assert report['complete'] is (reason is None)
    if reason:
        assert reason in report['reasons']
    else:
        assert report['verdict'] == 'PASS' and report['lidar_join']['samples'] == 1
        assert report['native_requests'] == []
        assert report['native_metrics_status'] == 'not_evaluated'
        assert report['native_metrics_reason'] == 'ENTRY_SURVEY_BEFORE_PREPARE'
        assert 'driver/manifest.json' in report['inputs']
        assert report['maps'][0]['evidence_source_counts']['verified_free'] == (damage == 'healthy_prior')
        assert report['maps'][0]['evidence_source_counts']['structure'] == (damage == 'healthy_structure')
        if damage == 'healthy_structure':
            assert 'runtime/map_owner/synthetic/structure.json' in report['inputs']


@pytest.mark.parametrize('damage,allow_priors,reason', [
    ('healthy_prior', False, 'OBSERVED_ONLY_PROVENANCE_MISMATCH'),
    ('healthy_prior', True, None),
    ('missing_authority', True, 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'),
    ('cell_declared_provenance', True, 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH')])
def test_prepare_prior_admission_is_explicit_and_identity_bound(tmp_path, damage, allow_priors, reason):
    options = fixture(tmp_path/'run', damage)
    process, report = invoke(options, tmp_path, allow_priors=allow_priors)
    assert process.returncode == (0 if reason is None else 1), report
    if reason:
        assert reason in report['reasons']
    else:
        assert report['maps'][0]['evidence_source_counts']['verified_free'] == 1
        assert report['lidar_join']['samples'] == 1


@pytest.mark.parametrize('damage', ['wrong_release', 'failed_release', 'changed_policy', 'same_handle',
    'new_epoch', 'new_generation', 'page_identity', 'splice', 'twice', 'incomplete', 'stale', 'exact',
    'rollback', 'clock', 'bad_expiry_epoch', 'bad_expiry_generation', 'bad_expiry_cursor', 'malformed_expiry',
    'bad_expiry_state', 'bad_expiry_done', 'bad_expiry_payload',
    'wrong_final_release', 'failed_final_release', 'missing_final_release',
    'interrupted_release', 'interrupted_final_release', 'missing_sources', 'missing_log_odds'])
def test_invalid_replacement_cannot_mask_expiry(tmp_path, damage):
    from lidar_evidence import analyze
    run = tmp_path/'run'
    entry_fixture(run, 'retry_'+damage)
    report = analyze(run, consumer='entry-survey')
    assert report['verdict'] == 'FAIL'
    assert report['reasons'] == ['OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH']


@pytest.mark.parametrize('attempt', ['single', 'retry'])
@pytest.mark.parametrize('field', ['ok', 'before_ack', 'missing', 'state', 'epoch', 'generation',
                                   'config_digest', 'geometry_hash', 'clock_domain'])
def test_driver_validity_is_bound_to_completed_lease(tmp_path, attempt, field):
    from lidar_evidence import analyze, BROKEN_LEASE
    run = tmp_path/'run'
    entry_fixture(run, attempt+'_final_probe_'+field)
    report = analyze(run, consumer='entry-survey')
    if field in ('ok', 'before_ack'):
        assert report['verdict'] == 'PASS' and len(report['maps']) == 1
    else:
        assert report['verdict'] == 'FAIL' and report['reasons'] == [BROKEN_LEASE]
        assert 'maps' not in report


@pytest.mark.parametrize('attempt', ['single', 'retry'])
@pytest.mark.parametrize('damage,reason', [
    ('sensor_count', 'OBSERVER_SURFACE_VOLUME_DISAGREEMENT'),
    ('plausible_count', 'OBSERVER_SURFACE_VOLUME_DISAGREEMENT'),
    ('empty_count', 'OBSERVER_SURFACE_PAGE_SHAPE'),
])
def test_surface_sensor_provenance_matches_cells(tmp_path, attempt, damage, reason):
    options = fixture(tmp_path/'run', attempt+'_'+damage)
    process, report = invoke(options, tmp_path)
    assert process.returncode == 1 and report['reasons'] == [reason]
    assert 'maps' not in report


@pytest.mark.parametrize('layer', ['cargo', 'surface', 'measured_top', 'elevation_stats_v1'])
@pytest.mark.parametrize('fault', ['handle', 'identity', 'generation', 'expired', 'failed', 'missing'])
def test_entire_replacement_must_succeed_on_one_handle(tmp_path, layer, fault):
    from lidar_evidence import analyze, BROKEN_LEASE
    damage = 'missing_'+layer if fault == 'missing' else layer+'_'+fault
    run = tmp_path/'run'
    entry_fixture(run, 'retry_'+damage)
    report = analyze(run, consumer='entry-survey')
    assert report['verdict'] == 'FAIL' and report['reasons'] == [BROKEN_LEASE]
    assert 'maps' not in report


@pytest.mark.parametrize('layer,reason', [
    ('cargo', 'OBSERVER_CARGO_SENSOR_PROVENANCE_MISMATCH'),
    ('surface', 'OBSERVER_SURFACE_VOLUME_DISAGREEMENT'),
])
def test_replacement_payload_contradicts_cells(tmp_path, layer, reason):
    from lidar_evidence import analyze
    run = tmp_path/'run'
    fixture(run, 'retry_'+layer+'_conflict')
    report = analyze(run)
    assert report['verdict'] == 'FAIL' and report['reasons'] == [reason]


@pytest.mark.parametrize('refusal', ['STALE', 'SNAPSHOT_PRESSURE'])
@pytest.mark.parametrize('outcome', ['ok', 'exhausted', 'rollback'])
def test_startup_refusals_preserve_one_replacement(tmp_path, refusal, outcome):
    from lidar_evidence import analyze, BROKEN_LEASE
    run = tmp_path/'run'
    entry_fixture(run, 'retry_'+refusal+'_'+outcome)
    report = analyze(run, consumer='entry-survey')
    if outcome == 'ok':
        assert report['verdict'] == 'PASS' and len(report['maps']) == 1
        assert report['maps'][0]['recovered_read']['discarded_pages'] == 3
    else:
        assert report['verdict'] == 'FAIL' and report['reasons'] == [BROKEN_LEASE]


@pytest.mark.parametrize('damage', ['retry_basic', 'retry_release_interleaved'])
def test_configured_layers_and_asynchronous_release(tmp_path, damage):
    from lidar_evidence import analyze
    run = tmp_path/'run'
    entry_fixture(run, damage)
    report = analyze(run, consumer='entry-survey')
    assert report['verdict'] == 'PASS', report['reasons']
    assert report['maps'][0]['recovered_read']['replacement_handle'] == 'synthetic-lease'


def test_historical_prepare_scene_request_can_precede_release_ack(tmp_path):
    from lidar_evidence import analyze
    run = tmp_path/'run'
    fixture(run, 'single_scene_interleaved')
    report = analyze(run)
    assert report['verdict'] == 'PASS' and len(report['maps']) == 1


def test_complete_cells_are_discarded_when_next_layer_expires(tmp_path):
    from lidar_evidence import analyze
    run = tmp_path/'run'
    entry_fixture(run, 'retry_original_top_expired')
    report = analyze(run, consumer='entry-survey')
    assert report['verdict'] == 'PASS', report['reasons']
    receipt, = report['maps']
    assert receipt['identity']['map_revision'] == 2
    assert receipt['recovered_read']['discarded_pages'] == 1


def test_scan_export_excludes_expired_prefix(tmp_path):
    import numpy as np
    import lidar_evidence as evidence
    import uld_scan_audit

    run = tmp_path/'run'
    fixture(run, 'retry_recovered')
    inputs = evidence.Inputs(run)
    rows = evidence.boundary_records(inputs, [])
    config = evidence.map_configuration(inputs, [])
    maps, missing = uld_scan_audit._map_arrays(inputs, rows, config, tmp_path, 'prepare')
    assert not missing and len(maps) == 1
    receipt, = maps
    assert receipt['recovered_read'] == dict(expired_handle='expired', discarded_pages=3,
                                             replacement_handle='synthetic-lease')
    assert receipt['pages'] == 1 and receipt['page_files'] == ['19.cdr.gz']
    with np.load(tmp_path/receipt['array']) as exported:
        assert exported['states'].size == np.prod(config.dimensions_xyz)
        assert 2 not in exported['states']


@pytest.mark.parametrize('authority,accepted', [('', False), ('c'*64, True)])
def test_structural_cells_require_configured_model(authority, accepted):
    from lidar_evidence import volume_metrics, EvidenceError
    if accepted:
        result = volume_metrics(bytes([2, 1]), bytes([3, 1]), (2, 1, 1),
                                allow_priors=True, structure_model_sha256=authority)
        assert result['evidence_source_counts'] == dict(sensor=1, structure=1, verified_free=0, unknown=0)
    else:
        with pytest.raises(EvidenceError, match='PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'):
            volume_metrics(bytes([2, 1]), bytes([3, 1]), (2, 1, 1), allow_priors=True)


@pytest.mark.parametrize('damage', CASES)
def test_official_cli(damage, tmp_path):
    options = fixture(tmp_path/'run', damage)
    completed, report = invoke(options, tmp_path)
    verdict, reason = CASES[damage]
    assert completed.returncode == (0 if verdict == 'PASS' else 1), completed.stderr
    assert report['verdict'] == verdict, report
    assert report['complete'] == (verdict == 'PASS')
    if reason:
        assert reason in report['reasons'], report
    if verdict == 'PASS':
        assert report['lidar_join']['samples'] == 1
        metric = report['maps'][0]
        assert metric['columns']['all_active_cells_free'] == 2
        assert metric['columns']['any_free'] == (4 if damage == 'unknown_fragmentation' else 3)
        assert metric['vertical_blocked_runs']['count'] == (4 if damage == 'unknown_fragmentation' else 2)
        assert report['native_requests'][0]['world_objects'] == 2
        assert report['native_requests'][0]['voxel_objects'] == 1
        assert report['native_requests'][0]['caller_elapsed_s'] == 1.
        if damage in ('native_caller_deadline', 'native_caller_transport'):
            assert report['native_requests'][0]['server_elapsed_s'] is None
            assert report['native_requests'][0]['complete'] is None
            assert report['native_call_counts'] == dict(caller_recorded=1, server_responses=0, caller_only=1)
            assert report['native_metrics_status'] == 'not_evaluated'
        else:
            assert report['native_requests'][0]['server_elapsed_s'] == .5
            assert report['native_metrics_status'] == 'measured'
    if damage == 'snapshot_duplicate':
        assert report['bag_counts']['raw_snapshot_duplicates'] == 1


def write_controls(directory):
    directory.mkdir(parents=True, exist_ok=False)
    cases = []
    for damage, (verdict, reason) in CASES.items():
        folder = directory/damage
        folder.mkdir()
        options = fixture(folder/'run', damage)
        config = folder/'invocation.json'
        config.write_text(json.dumps(options, indent=2)+'\n')
        expect = dict(exit_code=0 if verdict == 'PASS' else 1, verdict=verdict)
        if reason:
            expect['reason_contains'] = reason
        cases.append(dict(id=damage, kind='healthy' if verdict == 'PASS' else 'negative',
            input=str(config.resolve()), expect=expect))
    matrix = dict(schema='gate-controls-v1', cwd=str(SCRIPTS.parents[1]),
        command=[sys.executable, str(SCRIPTS/'lidar_evidence.py'), '--input', '{input}', '--output', '{output}'],
        verdict_pointer='/verdict', reason_pointer='/reasons', timeout_s=20, cases=cases,
        tracked_files=[str((SCRIPTS/'lidar_evidence.py').resolve()), str(Path(__file__).resolve())] +
            [str(path.resolve()) for path in directory.rglob('*') if path.is_file()])
    path = directory/'controls.json'
    path.write_text(json.dumps(matrix, indent=2)+'\n')
    return path


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--write-controls', type=Path, required=True)
    args = parser.parse_args()
    print(write_controls(args.write_controls))


@pytest.mark.parametrize('damage,verdict', [
    ('healthy', 'PASS'), ('missing_raw', 'not_evaluated'),
    ('missing_masked', 'not_evaluated'), ('increase', 'FAIL'),
    ('slice', 'PASS'), ('orphan', 'not_evaluated'), ('receipt_count', 'not_evaluated')])
def test_direct_two_cloud(tmp_path, damage, verdict):
    from lidar_evidence import analyze, TOPICS
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2, PointField
    run = tmp_path/'run'
    fixture(run)
    path = run/'runtime/launch.json'
    manifest = json.loads(path.read_text())
    manifest['observer_inputs'] = dict(lidar_frontend='cpp_direct')
    path.write_text(json.dumps(manifest))
    with sqlite3.connect(run/'sensor_window/window.db3') as db:
        topic_ids = dict(db.execute('SELECT name,id FROM topics'))
        db.execute('DELETE FROM messages WHERE topic_id=?', (topic_ids[TOPICS['settled']],))
        if damage.startswith('missing_'):
            db.execute('DELETE FROM messages WHERE topic_id=?', (topic_ids[TOPICS[damage[8:]]],))
        if damage in ('slice', 'orphan', 'increase', 'receipt_count'):
            stage = 'raw' if damage in ('slice', 'orphan') else 'masked'
            topic = topic_ids[TOPICS[stage]]
            cloud = deserialize_message(db.execute('SELECT data FROM messages WHERE topic_id=?',
                (topic,)).fetchone()[0], PointCloud2)
            if stage == 'raw':
                cloud.header.stamp.nanosec = 100
                cloud.fields.append(PointField(name='timestamp', offset=12, datatype=8, count=1))
                cloud.width = 2
                cloud.point_step = 20
                cloud.row_step = 40
                low = 1_999_999_000 if damage == 'slice' else 2_000_000_100
                cloud.data = struct.pack('<fffdfffd', .1, .2, .3, low, .1, .2, .3, 2_000_001_000.)
            else:
                cloud.width = 2
                cloud.row_step = 24
                cloud.data = bytes(cloud.data)*2
                if damage == 'receipt_count':
                    db.execute('UPDATE messages SET data=? WHERE topic_id=?',
                        (serialize_message(cloud), topic_ids[TOPICS['raw']]))
            db.execute('UPDATE messages SET data=? WHERE topic_id=?', (serialize_message(cloud), topic))
    report = analyze(run)
    assert report['frontend_mode'] == 'cpp_direct'
    assert report['verdict'] == verdict, report['reasons']
    if verdict == 'PASS':
        assert 'settled' not in report['lidar_join']['witnesses'][0]


def test_direct_valid_witness_with_benign_unmatched_receipts(tmp_path):
    from lidar_evidence import analyze, TOPICS
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2
    from uld_occ_observer.msg import UpdateReceipt

    run = tmp_path/'run'
    fixture(run)
    path = run/'runtime/launch.json'
    manifest = json.loads(path.read_text())
    manifest['observer_inputs'] = dict(lidar_frontend='cpp_direct')
    path.write_text(json.dumps(manifest))
    with sqlite3.connect(run/'sensor_window/window.db3') as db:
        topic_ids = dict(db.execute('SELECT name,id FROM topics'))
        db.execute('DELETE FROM messages WHERE topic_id=?', (topic_ids[TOPICS['settled']],))
        cloud = deserialize_message(db.execute('SELECT data FROM messages WHERE topic_id=?',
            (topic_ids[TOPICS['raw']],)).fetchone()[0], PointCloud2)
        receipt = deserialize_message(db.execute('SELECT data FROM messages WHERE topic_id=?',
            (topic_ids[TOPICS['receipts']],)).fetchone()[0], UpdateReceipt)
        for offset, reason in enumerate(('outside_uld', 'after_snapshot'), 1):
            extra_cloud, extra_receipt = copy.deepcopy(cloud), copy.deepcopy(receipt)
            stamp = receipt.input_stamp_ns + offset
            extra_cloud.header.stamp.nanosec += offset
            extra_receipt.input_stamp_ns = stamp
            extra_receipt.observation_id = str(stamp)
            extra_receipt.identity.last_integrated_stamp_ns = stamp
            if reason == 'outside_uld':
                extra_receipt.free_keys = extra_receipt.hit_keys = 0
            else:
                extra_receipt.identity.observed_revision += 1
                extra_receipt.identity.map_revision += 1
            for stage, message in (('raw', extra_cloud), ('masked', extra_cloud),
                                   ('receipts', extra_receipt)):
                db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                    (topic_ids[TOPICS[stage]], stamp + 100, serialize_message(message)))
    report = analyze(run)
    assert report['verdict'] == 'PASS', report['reasons']
    assert report['frontend_mode'] == 'cpp_direct'
    assert report['lidar_join']['samples'] == 1
    assert report['lidar_join']['unmatched_reasons'] == {
        'NO_ADMITTED_IN_DOMAIN_LIDAR_EVIDENCE': 1,
        'NO_USABLE_MAP_MATCHING_LIDAR_RECEIPT': 1}


def test_missing_launch_manifest_is_not_evaluated(tmp_path):
    from lidar_evidence import analyze
    run = tmp_path/'run'
    fixture(run)
    (run/'runtime/launch.json').unlink()
    report = analyze(run)
    assert report['verdict'] == 'not_evaluated', report['reasons']
    assert 'NO_ARCHIVED_MAP_CONFIGURATION' in report['reasons']
    assert not any('INPUT_MISSING' in reason for reason in report['reasons'])


@pytest.mark.parametrize('state,allow_priors,reason', [
    (2, True, None),
    (2, False, 'OBSERVED_ONLY_PROVENANCE_MISMATCH'),
    (1, True, 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'),
    (0, True, 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH'),
])
def test_placed_cargo_authority(state, allow_priors, reason):
    from lidar_evidence import volume_metrics, EvidenceError
    if reason:
        with pytest.raises(EvidenceError, match=reason):
            volume_metrics(bytes([state]), bytes([5]), (1, 1, 1), allow_priors=allow_priors)
    else:
        volume_metrics(bytes([state]), bytes([5]), (1, 1, 1), allow_priors=allow_priors)
