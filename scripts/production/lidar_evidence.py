#!/usr/bin/env python3
"""Audit retained observed LiDAR acquisitions and their actual map/native consumers.

No ROS node is created. This is a finite evidence gate, not an accuracy,
collision-free-route, speed or reliability estimate. See lidar_evidence.md.
"""
import argparse
from collections import Counter, deque
import gzip
import hashlib
import io
import json
import math
import re
from pathlib import Path
import sqlite3
import struct


TOPICS = dict(raw='/livox/lidar', settled='/luggage/observation/lidar_points_unmasked',
              masked='/luggage/observation/lidar_points', receipts='/uld_occ_observer/receipts')
MAX_FILE = 8 * 1024**3
# Up to9 snapshots x2GiB payload, plus8GiB for SQLite overhead/maps/native CDR.
# This is a capture-input bound, independent of process memory and case storage.
MAX_TOTAL_INPUT = 26 * 1024**3
MAX_MESSAGE = 64 * 1024**2
MAX_ROWS = 250000
MAX_BOUNDARIES = 20000
MAX_MAPS = 64
MAX_NATIVE = 2000
MAX_WITNESSES = 64
BROKEN_LEASE = 'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'
CAPTURE_VALIDITY = ('observed_only_capture_validity', 'entry_survey_capture_validity')
# The driver can archive its receipt and sensor samples before the release
# callback runs. Keep errors, stage transitions and other RPCs visible.
RELEASE_DIAGNOSTICS = {
    'failure_map_receipt', 'failure_depth_status', 'failure_lidar_status', 'failure_self_mask_status',
    'failure_lidar', 'failure_optical_rays', 'failure_detection_frame', 'failure_top_domain',
    'failure_rgb', 'failure_depth', 'failure_info', 'failure_joints', 'physics_release_report',
}


class EvidenceError(ValueError):
    pass


def require(condition, reason):
    if not condition:
        raise EvidenceError(reason)


class Inputs:
    """Hash original bytes by streaming; all consumed files must remain unchanged."""
    def __init__(self, run):
        self.run = run.resolve()
        self.files = {}

    def path(self, value, directory=None):
        path = ((directory or self.run) / value).resolve()
        require(path.is_relative_to(self.run), 'INPUT_OUTSIDE_RUN: '+str(value))
        require(path.is_file(), 'INPUT_MISSING: '+str(value))
        return path

    def track(self, path):
        path = self.path(path)
        require(path.stat().st_size <= MAX_FILE, 'INPUT_SIZE_LIMIT: '+str(path))
        key = str(path.relative_to(self.run))
        require(sum(v['bytes'] for k, v in self.files.items() if k != key) + path.stat().st_size
                <= MAX_TOTAL_INPUT, 'TOTAL_INPUT_SIZE_LIMIT')
        digest = hashlib.sha256()
        with path.open('rb') as source:
            for chunk in iter(lambda: source.read(1024**2), b''):
                digest.update(chunk)
        key = str(path.relative_to(self.run))
        record = dict(bytes=path.stat().st_size, sha256=digest.hexdigest())
        require(key not in self.files or self.files[key] == record, 'INPUT_CHANGED: '+key)
        self.files[key] = record
        return path

    def read(self, path, limit=MAX_MESSAGE):
        path = self.track(path)
        require(path.stat().st_size <= limit, 'INPUT_READ_LIMIT: '+str(path))
        return path.read_bytes()

    def finish(self):
        for relative in list(self.files):
            self.track(self.run / relative)
        return self.files


def decode(raw, kind):
    from rclpy.serialization import deserialize_message
    return deserialize_message(raw, kind)


def reject_nonfinite_json(value):
    raise EvidenceError('NATIVE_NONFINITE_DIAGNOSTICS: '+value)


def stamp_ns(cloud):
    return cloud.header.stamp.sec * 10**9 + cloud.header.stamp.nanosec


def observed(identity):
    return (identity['clock_domain'] == 'ros' and identity['observed_revision'] > 0
            and identity['last_integrated_stamp_ns'] > 0
            and not identity['initialization_id'] and not identity['declared_by']
            and identity['initialization_stamp_ns'] == 0)


def scan_bags(inputs, start, end, missing, *, direct=False):
    topics_selected = {k: v for k, v in TOPICS.items() if not direct or k != 'settled'}
    from sensor_msgs.msg import PointCloud2
    from uld_occ_observer.msg import UpdateReceipt
    clouds = {name: {} for name in topics_selected if name != 'receipts'}
    receipts, seen, counts = [], set(), Counter()
    timing = {name: [] for name in topics_selected}
    paths = sorted(inputs.run.glob('sensor_window/**/*.db3'))
    require(len(paths) <= 64, 'BAG_COUNT_LIMIT')
    if not paths:
        missing.append('NO_SENSOR_BAGS')
    rows = 0
    for path in paths:
        inputs.track(path)
        wal = path.with_name(path.name+'-wal')
        require(not wal.exists() or wal.stat().st_size == 0, 'BAG_NOT_IMMUTABLE')
        with sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1', uri=True) as db:
            topics = {name: (topic_id, kind) for topic_id, name, kind in
                      db.execute('SELECT id,name,type FROM topics')}
            for stage, topic in topics_selected.items():
                if topic not in topics:
                    continue
                topic_id, kind = topics[topic]
                expected = 'uld_occ_observer/msg/UpdateReceipt' if stage == 'receipts' else 'sensor_msgs/msg/PointCloud2'
                require(kind == expected, 'TOPIC_TYPE_MISMATCH: '+topic)
                for message_id, timestamp, size in db.execute(
                        'SELECT id,timestamp,length(data) FROM messages WHERE topic_id=? ORDER BY timestamp,id',
                        (topic_id,)):
                    rows += 1
                    require(rows <= MAX_ROWS and size <= MAX_MESSAGE, 'BAG_MESSAGE_LIMIT')
                    data = db.execute('SELECT data FROM messages WHERE id=?', (message_id,)).fetchone()[0]
                    # One CDR at a time; never load a complete bag into memory.
                    digest = hashlib.sha256(data).hexdigest()
                    if (stage, digest) in seen:
                        counts[stage+'_snapshot_duplicates'] += 1
                        continue
                    seen.add((stage, digest))
                    msg = decode(data, UpdateReceipt if stage == 'receipts' else PointCloud2)
                    stamp = msg.input_stamp_ns if stage == 'receipts' else stamp_ns(msg)
                    if (start is not None and stamp < start) or (end is not None and stamp > end):
                        continue
                    counts[stage] += 1
                    timing[stage].append((int(timestamp), int(stamp)))
                    if stage == 'receipts':
                        receipts.append(msg)
                        continue
                    require(msg.header.frame_id == 'livox_frame', 'CLOUD_FRAME_MISMATCH: '+stage)
                    require(stamp > 0 and msg.width * msg.height > 0 and msg.point_step > 0,
                            'EMPTY_OR_INVALID_CLOUD: '+stage)
                    require(not msg.is_bigendian and all(sum(field.name == name for field in msg.fields) == 1
                            for name in ('x', 'y', 'z')), 'CLOUD_XYZ_LAYOUT_INVALID: '+stage)
                    require(all(field.count == 1 and field.datatype in (7, 8) and
                            field.offset + (4 if field.datatype == 7 else 8) <= msg.point_step
                            for field in msg.fields if field.name in ('x', 'y', 'z')),
                            'CLOUD_XYZ_LAYOUT_INVALID: '+stage)
                    require(msg.row_step >= msg.width * msg.point_step and
                            len(msg.data) == msg.row_step * msg.height, 'CLOUD_SHAPE_MISMATCH: '+stage)
                    old = clouds[stage].get(stamp)
                    require(old is None or old['sha256'] == digest, 'AMBIGUOUS_CLOUD_IDENTITY: '+stage)
                    clouds[stage][stamp] = dict(sha256=digest, points=msg.width*msg.height,
                        frame=msg.header.frame_id, acquisition_stamp_ns=stamp)
                    if direct and stage == 'raw':
                        fields = [field for field in msg.fields if field.name == 'timestamp']
                        if fields:
                            require(len(fields) == 1 and fields[0].datatype == 8 and
                                    fields[0].count == 1 and fields[0].offset + 8 <= msg.point_step,
                                    'RAW_TIMESTAMP_LAYOUT_INVALID')
                            times = [struct.unpack_from('<d', msg.data,
                                row * msg.row_step + col * msg.point_step + fields[0].offset)[0]
                                for row in range(msg.height) for col in range(msg.width)]
                            require(all(math.isfinite(t) and t > 0 for t in times),
                                    'RAW_TIMESTAMP_INVALID')
                            clouds[stage][stamp]['scan_window_ns'] = [int(min(times)), int(max(times))]

    for stage in topics_selected:
        if not counts[stage]:
            missing.append('NO_'+stage.upper()+'_SAMPLES')
    scopes = {}
    for stage, samples in timing.items():
        scopes[stage] = dict(samples=len(samples),
            bag_timestamp_ns=[min(t[0] for t in samples), max(t[0] for t in samples)] if samples else None,
            acquisition_stamp_ns=[min(t[1] for t in samples), max(t[1] for t in samples)] if samples else None)
    return clouds, receipts, dict(counts), scopes


def boundary_records(inputs, missing):
    path = inputs.run/'runtime/prepare/boundaries.jsonl'
    if not path.exists():
        missing.append('NO_PREPARE_BOUNDARIES')
        return []
    raw = inputs.read(path, 16*1024**2)
    rows = [json.loads(line) for line in raw.splitlines() if line.strip()]
    require(len(rows) <= MAX_BOUNDARIES, 'BOUNDARY_COUNT_LIMIT')
    return rows


def entry_survey_records(inputs, missing, *, include_driver=False):
    """Adapt hash-bound driver CDR records to the existing native page reader."""
    manifest = inputs.run/'driver/manifest.json'
    if not manifest.exists():
        missing.append('NO_ENTRY_SURVEY_DRIVER_MANIFEST')
        return []
    driver = json.loads(inputs.read(manifest, 16*1024**2))
    records = driver.get('records')
    require(isinstance(records, list), 'ENTRY_SURVEY_RECORDS_REQUIRED')
    rows = []
    services = dict(observer_get_snapshot='GetSnapshot', observer_release='ReleaseSnapshot',
                    entry_survey_validity='GetValidity', read_cargo_geometry='ReadCargoGeometry',
                    observer_read_surface='ReadSurface', observer_read_cells='ReadCells',
                    observer_read_measured_top='ReadMeasuredTop',
                    observer_read_elevation_stats_v1='ReadElevationStatsV1')
    services.update({stage: 'GetValidity' for stage in CAPTURE_VALIDITY})
    kinds = {name+'_'+part.lower(): service+'_'+part for name, service in services.items()
             for part in ('Request', 'Response')}
    for record in records:
        require(isinstance(record, dict) and isinstance(record.get('file'), str),
                'ENTRY_SURVEY_RECORD_INVALID')
        match = re.fullmatch(r'\d+_(.+)\.cdr', Path(record['file']).name)
        name = match[1] if match else 'unknown'
        if name not in kinds:
            # Preserve stage boundaries. A later failure diagnostic can read
            # a complete volume but cannot repair an earlier survey capture.
            if not include_driver:
                rows.append(dict(boundary=name))
                continue
        else:
            require(record.get('ros_type', '').startswith('uld_occ_observer.srv.')
                    and record['ros_type'].endswith('.'+kinds[name]), 'ENTRY_SURVEY_RECORD_TYPE_MISMATCH')
        path = inputs.path(record['file'], inputs.run/'driver')
        rows.append(dict(boundary=name, file=str(path), bytes=record['bytes'],
                         sha256=record['sha256'], stored_sha256=record.get('stored_sha256', record['sha256'])))
    require(len(rows) <= MAX_BOUNDARIES, 'BOUNDARY_COUNT_LIMIT')
    if not any(row['boundary'] in kinds for row in rows):
        missing.append('NO_ENTRY_SURVEY_MAP_BOUNDARIES')
    return rows


def boundary_bytes(inputs, row):
    path = inputs.path(row['file'], inputs.run/'runtime/prepare')
    stored = inputs.read(path)
    require(hashlib.sha256(stored).hexdigest() == row['stored_sha256'], 'BOUNDARY_STORED_HASH_MISMATCH')
    require(type(row['bytes']) is int and 0 <= row['bytes'] <= MAX_MESSAGE, 'BOUNDARY_RAW_SIZE_LIMIT')
    if path.suffix == '.gz':
        with gzip.GzipFile(fileobj=io.BytesIO(stored)) as stream:
            raw = stream.read(MAX_MESSAGE+1)
    else:
        raw = stored
    require(len(raw) == row['bytes'] and hashlib.sha256(raw).hexdigest() == row['sha256'],
            'BOUNDARY_RAW_HASH_OR_SIZE_MISMATCH')
    return raw


def boundary_message(inputs, row, kind):
    return decode(boundary_bytes(inputs, row), kind)


def map_configuration(inputs, missing):
    from luggage_mapping.observer import ObserverConfiguration
    path = inputs.run/'runtime/launch.json'
    if not path.exists():
        missing.append('NO_ARCHIVED_MAP_CONFIGURATION')
        return None
    launch = json.loads(inputs.read(path))
    owner = launch.get('map_owner', {})
    if owner.get('backend') not in (None, 'observer'):
        missing.append('OBSERVER_BACKEND_REQUIRED')
        return None
    # Launch points to archived owner bytes. Never read current/default geometry.
    config_paths = []
    for field in ('geometry_file', 'config_file'):
        value = owner.get(field)
        if not value:
            missing.append('NO_ARCHIVED_MAP_CONFIGURATION')
            return None
        path = Path(value)
        if path.is_absolute() and not path.is_relative_to(inputs.run):
            # A run can be moved while retaining its original absolute manifest.
            parts = path.parts
            require('map_owner' in parts, 'CONFIGURATION_NOT_ARCHIVED')
            path = inputs.run/'runtime'/Path(*parts[parts.index('map_owner'):])
        config_paths.append(inputs.track(path))
    config = ObserverConfiguration.load(*config_paths)
    if config.structure_model_sha256:
        import yaml
        owner_config = yaml.safe_load(inputs.read(config_paths[1]))
        # Configuration validation loads this projection; retain its bytes in
        # the audit identity as well, not just the configuration's declared SHA.
        inputs.track(inputs.path(owner_config['structure_file'], config_paths[1].parent))
    return config


def volume_metrics(states, sources, dimensions, *, allow_priors=False,
                   structure_model_sha256='', verified_empty_sha256=''):
    """X-fastest cells; inactive voxels do not block or establish free columns."""
    import numpy as np
    nx, ny, nz = dimensions
    values = np.frombuffer(states, dtype=np.uint8).reshape(nz, ny, nx)
    evidence = np.frombuffer(sources, dtype=np.uint8).reshape(nz, ny, nx)
    active, free = values != 3, values == 1
    require(bool(np.all(values <= 3)), 'INVALID_NATIVE_CELL_STATE')
    if allow_priors:
        legal = (((values == 0) | (values == 3)) & (evidence == 0)
                 | ((values == 1) | (values == 2)) & (evidence == 1)
                 | (values == 1) & (evidence == 4) & bool(verified_empty_sha256)
                 | (values == 2) & (evidence == 3) & bool(structure_model_sha256)
                 | (values == 2) & (evidence == 5))
        require(bool(np.all(legal)), 'PRIOR_CELL_AUTHORITY_OR_STATE_MISMATCH')
    else:
        require(bool(np.all(evidence <= 1)), 'OBSERVED_ONLY_PROVENANCE_MISMATCH')
        require(bool(np.all(evidence[(values == 1) | (values == 2)] == 1)), 'KNOWN_CELL_WITHOUT_SENSOR_PROVENANCE')
    active_columns = active.any(axis=0)
    blocked = active & ~free
    starts = blocked.copy()
    starts[1:] &= ~blocked[:-1]
    lengths = Counter()
    # Counting vertical runs preserves unknown fragmentation, not just projection.
    for iy, ix in zip(*np.where(active_columns)):
        length = 0
        for flag in blocked[:, iy, ix]:
            if flag:
                length += 1
            elif length:
                lengths[str(length)] += 1
                length = 0
        if length:
            lengths[str(length)] += 1
    return dict(dimensions_xyz=list(dimensions), evidence_source_counts=dict(
        sensor=int((active & (evidence == 1)).sum()), structure=int((active & (evidence == 3)).sum()),
        verified_free=int((active & (evidence == 4)).sum()), unknown=int((active & (evidence == 0)).sum())),
        cells=dict(total=int(values.size),
        active=int(active.sum()), free=int(free.sum()), unknown=int((values == 0).sum()),
        occupied=int((values == 2).sum()), inactive=int((values == 3).sum())),
        columns=dict(total=nx*ny, active=int(active_columns.sum()),
            any_free=int(free.any(axis=0).sum()),
            all_active_cells_free=int(((free | ~active).all(axis=0) & active_columns).sum())),
        vertical_blocked_runs=dict(count=int(starts.sum()), lengths_cells=dict(lengths),
            rule='active and state != free; consecutive Z only'))


def _capture_completion(inputs, rows, config, lease, *, require_release, probes=CAPTURE_VALIDITY):
    """Keep the volume provisional through release and any final GetValidity RPC."""
    from luggage_mapping.observer import capture_validity_error, release_acknowledged
    from uld_occ_observer.srv import GetValidity, ReleaseSnapshot

    # Older cell-only recordings lack a release pair. A replacement always needs it.
    release_pending = bool(rows and rows[0]['boundary'] == 'observer_release_request')
    require(release_pending or not require_release, BROKEN_LEASE)
    if release_pending:
        request = boundary_message(inputs, rows.popleft(), ReleaseSnapshot.Request)
        require(request.handle == lease.handle, BROKEN_LEASE)
    # An archived acknowledgement may precede, interrupt or follow the probe.
    probe = None
    checked = False
    while rows:
        name = rows[0]['boundary']
        stage, _, part = name.rpartition('_')
        if name == 'observer_release_response':
            require(release_pending and release_acknowledged(
                boundary_message(inputs, rows.popleft(), ReleaseSnapshot.Response)), BROKEN_LEASE)
            release_pending = False
        elif not require_release and release_pending and (
                name in RELEASE_DIAGNOSTICS or name in ('scene_request', 'current_scene_request')):
            # Historical single-attempt Prepare could request its scene while releasing.
            rows.popleft()
        elif stage in probes:
            if part == 'request':
                require(probe is None, BROKEN_LEASE)
                boundary_message(inputs, rows.popleft(), GetValidity.Request)
                probe = stage
            else:
                require(part == 'response' and stage == probe and not checked, BROKEN_LEASE)
                stamp = boundary_message(inputs, rows.popleft(), GetValidity.Response)
                require(not capture_validity_error(stamp, config, lease.identity['epoch'], lease.generation),
                        BROKEN_LEASE)
                checked = True
        else:
            break
    require(not release_pending and (probe is None or checked), BROKEN_LEASE)
    return checked


def _replacement_lease(inputs, rows, config, handle, leases):
    """Only an immediate restart of the same acquisition can retire an expiry."""
    from uld_occ_observer.srv import GetSnapshot
    from luggage_mapping.observer import CaptureRetry, LeaseIdentity, lease_age_admitted

    previous, query = leases[handle]

    def take(name, kind):
        row = rows.popleft() if rows else None
        require(row and row['boundary'] == name, BROKEN_LEASE)
        return boundary_message(inputs, row, kind)

    # Strict survey rechecks validity before its second read.
    checked = _capture_completion(inputs, rows, config, previous, require_release=True,
                                  probes=('entry_survey_validity',))
    require(query is not None and not query.exact_revision
            and query.expected_epoch == previous.identity['epoch']
            and query == take('observer_get_snapshot_request', GetSnapshot.Request), BROKEN_LEASE)
    retry = CaptureRetry(previous)
    while True:
        lease = take('observer_get_snapshot_response', GetSnapshot.Response)
        retry.check_replacement(lease)
        if lease.status == 'OK':
            break
        # Startup polls the same request after a transient refusal. Only a
        # successful GetSnapshot consumes the single replacement lease.
        require(not checked and take('observer_get_snapshot_request', GetSnapshot.Request) == query,
                BROKEN_LEASE)
    replacement = LeaseIdentity.from_response(lease)
    require(lease.handle not in leases and observed(replacement.identity)
            and lease_age_admitted(lease, query.max_age_ms, static_environment=query.allow_stale),
            BROKEN_LEASE)
    leases[lease.handle] = replacement, query
    return lease.handle


def _replacement_capture(inputs, rows, config, handle, identity, generation):
    """Replay the configured reads in order. No cells escape before release."""
    from luggage_mapping.observer import ObserverSnapshotPort, admit_response, assemble_snapshot
    from uld_occ_observer.srv import (ReadCargoGeometry, ReadCells, ReadSurface, ReadMeasuredTop,
                                     ReadElevationStatsV1)

    files = []

    def take(name, kind):
        row = rows.popleft() if rows else None
        require(row and row['boundary'] == name, BROKEN_LEASE)
        if kind is ReadCells.Response:
            files.append(Path(row['file']).name)
        return boundary_message(inputs, row, kind)

    def pages(name, service, count, evidence=None):
        def fetch(**args):
            request = take('observer_'+name+'_request', service.Request)
            require(request == service.Request(**args), BROKEN_LEASE)
            page = take('observer_'+name+'_response', service.Response)
            admit_response(page, identity, generation)
            return page

        return ObserverSnapshotPort.read_pages(config, name, handle, count, identity, generation,
                                               fetch, evidence=evidence)

    require(take('read_cargo_geometry_request', ReadCargoGeometry.Request).handle == handle, BROKEN_LEASE)
    cargo = take('read_cargo_geometry_response', ReadCargoGeometry.Response)
    admit_response(cargo, identity, generation)
    nx, ny, nz = config.dimensions_xyz
    columns = pages('read_surface', ReadSurface, nx*ny)
    sources = bytearray()
    states = pages('read_cells', ReadCells, nx*ny*nz, sources)
    if config.measured_top:
        tops = pages('read_measured_top', ReadMeasuredTop, nx*ny)
        for column in columns:
            x, y = column['x'], column['y']
            require(0 <= x < nx and 0 <= y < ny, BROKEN_LEASE)
            present, z = tops[y*nx+x]
            column.update(has_measured_top=present, measured_top_z=z)
    elevation = (pages('read_elevation_stats_v1', ReadElevationStatsV1, nx*ny)
                 if config.elevation_stats.enabled else None)
    # Reuse the runtime's cargo, surface/volume and elevation consistency gates.
    assemble_snapshot(config, identity, generation, columns, states, scene_revision='audit',
                      request_id='recovered-read', evidence_sources=sources,
                      cargo_geometry_json=cargo.geometry_json,
                      cargo_sensor_free_indices=cargo.sensor_free_indices_under_cargo,
                      elevation_stats_v1=elevation)
    return dict(handle=handle, states=states, sources=sources, files=files)


def native_maps(inputs, rows, config, missing, *, allow_priors=False, completed=None, first_only=False):
    from luggage_mapping.observer import (LeaseIdentity, admit_response, cell_page_shape_matches, expired_handle,
                                          lease_age_admitted, matches_configuration,
                                          surface_page_columns, validate_surface_columns)
    from uld_occ_observer.srv import (GetSnapshot, ReadCargoGeometry, ReadCells, ReadSurface,
                                     ReadMeasuredTop, ReadElevationStatsV1)
    maps, leases, pending, current = [], {}, None, None
    if config is None:
        return maps
    rows = deque(rows)
    surfaces = {}
    query = None
    retired = set()
    layers = dict(read_cargo_geometry=ReadCargoGeometry, observer_read_surface=ReadSurface,
                  observer_read_cells=ReadCells, observer_read_measured_top=ReadMeasuredTop,
                  observer_read_elevation_stats_v1=ReadElevationStatsV1)
    total = math.prod(config.dimensions_xyz)

    def finish(capture, recovery=None):
        lease, _ = leases[capture['handle']]
        identity, generation = lease.identity, lease.generation
        states, sources, files = capture['states'], capture['sources'], capture['files']
        if lease.handle in surfaces:
            validate_surface_columns(config, surfaces.pop(lease.handle), states, sources)
        _capture_completion(inputs, rows, config, lease, require_release=recovery is not None)
        metrics = volume_metrics(states, sources, config.dimensions_xyz,
            allow_priors=allow_priors, structure_model_sha256=config.structure_model_sha256,
            verified_empty_sha256=identity.get('verified_empty_sha256', ''))
        require(metrics['cells']['free'] + metrics['cells']['occupied'] > 0, 'NO_USABLE_OBSERVED_MAP_CELLS')
        maps.append(dict(identity=identity, validity_generation=generation,
            pages=len(files), states_sha256=hashlib.sha256(states).hexdigest(),
            evidence_sources_sha256=hashlib.sha256(sources).hexdigest(), **metrics))
        require(len(maps) <= MAX_MAPS, 'MAP_SAMPLE_LIMIT')
        if recovery is not None:
            maps[-1]['recovered_read'] = recovery
        if completed is not None:
            completed.append((bytes(states), bytes(sources), files))

    while rows:
        name = rows[0]['boundary']
        stem, _, part = name.rpartition('_')
        service = layers.get(stem)
        # Keep the completed cells provisional while the owner reads the
        # remaining columns. An expiry there discards the whole volume too.
        if (pending is None and current is not None and len(current['states']) == total
                and service not in (ReadMeasuredTop, ReadElevationStatsV1)):
            finish(current)
            current = None
            continue
        if first_only and maps:
            break
        row = rows.popleft()
        require(stem not in CAPTURE_VALIDITY, BROKEN_LEASE)
        if name in ('observer_get_snapshot_request', 'observer_get_snapshot_response'):
            require(pending is None, 'UNPAIRED_MAP_REQUEST')
            require(current is None, BROKEN_LEASE)
        if name == 'observer_get_snapshot_request':
            query = boundary_message(inputs, row, GetSnapshot.Request)
        elif name == 'observer_get_snapshot_response':
            message = boundary_message(inputs, row, GetSnapshot.Response)
            lease_query, query = query, None
            if message.status != 'OK':
                continue
            lease = LeaseIdentity.from_response(message)
            identity = lease.identity
            admit_response(message, identity, lease.generation)
            require(observed(identity), 'MAP_NOT_OBSERVED_ONLY')
            require(matches_configuration(message.identity, config), 'MAP_CONFIGURATION_IDENTITY_MISMATCH')
            require(message.handle and message.handle not in retired, BROKEN_LEASE)
            if lease_query is not None:
                require(lease_age_admitted(message, lease_query.max_age_ms,
                                           static_environment=lease_query.allow_stale), BROKEN_LEASE)
            leases[message.handle] = lease, lease_query
        elif service and part == 'request':
            require(pending is None, 'UNPAIRED_MAP_REQUEST')
            request = boundary_message(inputs, row, service.Request)
            require(request.handle not in retired, BROKEN_LEASE)
            require(request.handle in leases, 'MAP_LEASE_MISSING')
            pending = (service, request)
            if service is not ReadCells:
                require(current is None or current['handle'] == request.handle, BROKEN_LEASE)
                continue
            require(list(request.begin) == [0, 0, 0] and tuple(request.end) == config.dimensions_xyz,
                    'MAP_REGION_NOT_FULL_DOMAIN')
            require(0 < request.limit <= 65536, 'MAP_PAGE_PROGRESS_OR_COMPLETENESS')
            if request.cursor == 0:
                require(current is None, 'MAP_PAGES_INCOMPLETE')
                current = dict(handle=request.handle, states=bytearray(), sources=bytearray(), files=[])
            require(current is not None and current['handle'] == request.handle and
                    request.cursor == len(current['states']), 'MAP_CURSOR_MISMATCH')
        elif service and part == 'response':
            require(pending is not None and pending[0] is service, 'UNPAIRED_MAP_RESPONSE')
            request, pending = pending[1], None
            response = boundary_message(inputs, row, service.Response)
            handle = request.handle
            lease, _ = leases[handle]
            identity, generation = lease.identity, lease.generation
            if expired_handle(response, identity, generation):
                surfaces.pop(handle, None)
                discarded = len(current['files']) if current else 0
                current = None
                replacement = _replacement_lease(inputs, rows, config, handle, leases)
                new, _ = leases[replacement]
                capture = _replacement_capture(inputs, rows, config, replacement, new.identity, new.generation)
                retired.update((handle, replacement))
                finish(capture, dict(expired_handle=handle, discarded_pages=discarded,
                                     replacement_handle=replacement))
                continue
            admit_response(response, identity, generation)
            if service is ReadSurface:
                columns = surfaces.setdefault(handle, [])
                chunk = surface_page_columns(response)
                require(request.cursor == len(columns) and 0 < len(chunk) <= request.limit
                        and response.next_cursor == request.cursor + len(chunk)
                        and response.done == (response.next_cursor == math.prod(config.dimensions_xyz[:2])),
                        'OBSERVER_PAGE_PROGRESS_OR_COMPLETENESS')
                columns.extend(chunk)
            if service is not ReadCells:
                continue
            count = len(response.states)
            require(0 < count <= request.limit and cell_page_shape_matches(response)
                and response.next_cursor == request.cursor + count
                and response.next_cursor <= total and response.done == (response.next_cursor == total),
                'MAP_PAGE_PROGRESS_OR_COMPLETENESS')
            current['states'].extend(response.states)
            current['sources'].extend(response.evidence_sources)
            current['files'].append(Path(row['file']).name)
    if pending is None and current is not None and len(current['states']) == total:
        finish(current)
    elif pending is not None or current is not None:
        missing.append('MAP_PAGES_INCOMPLETE')
    if not maps:
        missing.append('NO_COMPLETE_NATIVE_MAP')
    return maps


def native_requests(inputs, rows, missing):
    from luggage_msgs.srv import CheckGraspLocalPaths
    pending, responded, events = None, None, []
    for row in rows:
        name = row['boundary']
        if name == 'local_request':
            require(pending is None, 'UNPAIRED_NATIVE_REQUEST')
            pending = (row, boundary_message(inputs, row, CheckGraspLocalPaths.Request))
            responded = None
        elif name == 'local_response':
            require(pending is not None, 'UNPAIRED_NATIVE_RESPONSE')
            start, request = pending
            response = boundary_message(inputs, row, CheckGraspLocalPaths.Response)
            require(all(getattr(request, field) == getattr(response, field) for field in
                        ('request_id', 'snapshot_id', 'model_sha256')), 'NATIVE_IDENTITY_MISMATCH')
            require(math.isfinite(request.budget_s) and request.budget_s > 0 and
                    math.isfinite(response.elapsed_s) and response.elapsed_s >= 0 and
                    row['monotonic_ns'] >= start['monotonic_ns'], 'NATIVE_TIMING_INVALID')
            diagnostics = json.loads(response.diagnostics_json or '{}',
                parse_constant=reject_nonfinite_json)
            require(isinstance(diagnostics, dict), 'NATIVE_DIAGNOSTICS_NOT_OBJECT')
            counters = {key: diagnostics[key] for key in
                ('ik_attempts', 'collision_checks', 'collision_rejections', 'phase_counts') if key in diagnostics}
            if len(counters) != 4:
                pass  # Missing diagnostics stay explicit in this sample, not a product failure.
            objects = request.scene.world.collision_objects
            events.append(dict(request_id=request.request_id, snapshot_id=request.snapshot_id,
                model_sha256=request.model_sha256, budget_s=request.budget_s,
                world_objects=len(objects), voxel_objects=sum('occ-voxel-' in o.id for o in objects),
                caller_start_monotonic_ns=start['monotonic_ns'], caller_end_monotonic_ns=row['monotonic_ns'],
                caller_elapsed_s=(row['monotonic_ns']-start['monotonic_ns'])/1e9,
                response_received=True, server_elapsed_s=response.elapsed_s, reason=response.reason, complete=response.complete,
                counters=counters, counters_complete=len(counters) == 4, request_file=start['file'], response_file=row['file']))
            require(len(events) <= MAX_NATIVE, 'NATIVE_SAMPLE_LIMIT')
            responded = pending
            pending = None
        elif name == 'local_terminal':
            require(pending is not None or responded is not None, 'UNPAIRED_NATIVE_TERMINAL')
            start, request = pending if pending is not None else responded
            terminal = json.loads(boundary_bytes(inputs, row), parse_constant=reject_nonfinite_json)
            require(all(terminal.get(field) == getattr(request, field) for field in
                        ('request_id', 'snapshot_id', 'model_sha256')) and
                    terminal.get('request_sha256') == start['sha256'], 'NATIVE_TERMINAL_IDENTITY_MISMATCH')
            began, ended = terminal.get('start_monotonic_ns'), terminal.get('end_monotonic_ns')
            require(type(began) is int and type(ended) is int and
                    start['monotonic_ns'] <= began <= ended <= row['monotonic_ns'] and
                    math.isfinite(request.budget_s) and request.budget_s > 0, 'NATIVE_TERMINAL_TIMING_INVALID')
            received = pending is None
            require(type(terminal.get('response_received')) is bool and
                    terminal['response_received'] == received, 'NATIVE_TERMINAL_RESPONSE_MISMATCH')
            reason = terminal.get('reason')
            require(isinstance(reason, str) and bool(reason), 'NATIVE_TERMINAL_REASON_INVALID')
            if not received:
                require(reason in ('CANCELLED_OR_DEADLINE', 'CALL_ERROR') or
                        reason.startswith('LOCAL_PATH_TRANSPORT_ERROR:'), 'NATIVE_TERMINAL_REASON_INVALID')
                objects = request.scene.world.collision_objects
                events.append(dict(request_id=request.request_id, snapshot_id=request.snapshot_id,
                    model_sha256=request.model_sha256, budget_s=request.budget_s,
                    world_objects=len(objects), voxel_objects=sum('occ-voxel-' in o.id for o in objects),
                    response_received=False, server_elapsed_s=None, complete=None, reason=None,
                    counters={}, counters_complete=False, request_file=start['file'], response_file=None))
                require(len(events) <= MAX_NATIVE, 'NATIVE_SAMPLE_LIMIT')
            events[-1].update(caller_start_monotonic_ns=began, caller_end_monotonic_ns=ended,
                caller_elapsed_s=(ended-began)/1e9, caller_reason=reason, terminal_file=row['file'])
            pending, responded = None, None
    if pending is not None:
        missing.append('NATIVE_RESPONSE_MISSING')
    return events


def join_acquisitions(clouds, receipts, maps, missing, *, direct=False):
    from luggage_mapping.observer import identity_record
    witnesses, reasons, seen = [], Counter(), set()
    last_direct_stamp = 0
    for receipt in receipts:
        if receipt.sensor_id != 'livox' or receipt.status != 'INTEGRATED':
            continue
        identity = identity_record(receipt.identity)
        key = (identity['epoch'], receipt.sensor_id, receipt.observation_id)
        require(key not in seen, 'CONFLICTING_INTEGRATED_RECEIPTS')
        seen.add(key)
        stamp = receipt.input_stamp_ns
        if receipt.observation_id != str(stamp):
            reasons['RECEIPT_OBSERVATION_ID_MISMATCH'] += 1
            continue
        raw = clouds['raw'].get(stamp)
        if direct and raw is None:
            candidates = [sample for sample in clouds['raw'].values()
                if sample.get('scan_window_ns', [1, 0])[0] <= stamp <=
                   sample.get('scan_window_ns', [1, 0])[1]]
            require(len(candidates) <= 1, 'AMBIGUOUS_RAW_SCAN_WINDOW')
            raw = candidates[0] if candidates else None
        absent = [stage for stage, samples in clouds.items()
                  if (raw is None if stage == 'raw' else stamp not in samples)]
        if absent:
            reasons['ACQUISITION_CHAIN_MISSING_'+ '_'.join(absent).upper()] += 1
            continue
        if direct:
            require(stamp > last_direct_stamp, 'DIRECT_STAMPS_NOT_MONOTONIC')
            last_direct_stamp = stamp
            require(clouds['masked'][stamp]['points'] <= raw['points'],
                    'CLOUD_CHAIN_POINT_COUNT_INCREASE')
        else:
            require(clouds['masked'][stamp]['points'] <= clouds['settled'][stamp]['points']
                    <= raw['points'], 'CLOUD_CHAIN_POINT_COUNT_INCREASE')
        if not (receipt.raw_points == clouds['masked'][stamp]['points'] and
                0 < receipt.accepted_points <= receipt.raw_points and receipt.free_keys + receipt.hit_keys > 0):
            reasons['NO_ADMITTED_IN_DOMAIN_LIDAR_EVIDENCE'] += 1
            continue
        matched = [index for index, snapshot in enumerate(maps) if observed(identity) and
            all(identity[field] == snapshot['identity'][field] for field in
                ('epoch', 'geometry_hash', 'config_digest', 'clock_domain', 'initialization_id', 'declared_by', 'initialization_stamp_ns'))
            and identity['map_revision'] <= snapshot['identity']['map_revision']
            and identity['observed_revision'] <= snapshot['identity']['observed_revision']
            and stamp <= identity['last_integrated_stamp_ns'] <= snapshot['identity']['last_integrated_stamp_ns']]
        if not matched:
            reasons['NO_USABLE_MAP_MATCHING_LIDAR_RECEIPT'] += 1
            continue
        witnesses.append(dict(acquisition_stamp_ns=stamp, frame='livox_frame', sensor_id=receipt.sensor_id,
            observation_id=receipt.observation_id, receipt_identity=identity,
            raw_points=receipt.raw_points, accepted_points=receipt.accepted_points,
            free_keys=receipt.free_keys, hit_keys=receipt.hit_keys,
            raw=raw, **({} if direct else dict(settled=clouds['settled'][stamp])),
            masked=clouds['masked'][stamp],
            matching_map_indexes=matched))
    if not witnesses:
        missing.extend(reasons or ['NO_SENSOR_JOINED_INTEGRATED_LIDAR_RECEIPT'])
    return dict(samples=len(witnesses), witnesses=witnesses[:MAX_WITNESSES],
                witnesses_truncated=len(witnesses) > MAX_WITNESSES, unmatched_reasons=dict(reasons))


def analyze(run, start=None, end=None, *, consumer='prepare', allow_priors=False):
    require(consumer in ('prepare', 'entry-survey'), 'INVALID_EVIDENCE_CONSUMER')
    require(start is None or end is None or start <= end, 'ACQUISITION_SCOPE_REVERSED')
    inputs = Inputs(run)
    result = dict(schema='lidar-evidence-v1', run=str(inputs.run), consumer=consumer,
        allow_priors=allow_priors or consumer == 'entry-survey', verdict='not_evaluated', complete=False, reasons=[],
        scope='retained measured acquisitions and immutable native consumers; finite evidence, no performance or reliability bar',
        requested_acquisition_scope_ns=[start, end], limits=dict(file_bytes=MAX_FILE,
            total_input_bytes=MAX_TOTAL_INPUT, message_bytes=MAX_MESSAGE, bag_rows=MAX_ROWS, boundary_rows=MAX_BOUNDARIES,
            maps=MAX_MAPS, native_requests=MAX_NATIVE, witness_examples=MAX_WITNESSES))
    try:
        launch_path = inputs.run/'runtime/launch.json'
        launch = json.loads(inputs.read(launch_path)) if launch_path.exists() else {}
        direct = launch.get('observer_inputs', {}).get('lidar_frontend') == 'cpp_direct'
        result['frontend_mode'] = 'cpp_direct' if direct else 'legacy_three_cloud'
        clouds, receipts, counts, scopes = scan_bags(inputs, start, end, result['reasons'], direct=direct)
        result.update(bag_counts=counts, retained_scope=scopes, receipt_status_counts=dict(Counter(
            receipt.sensor_id+':'+receipt.status for receipt in receipts)))
        rows = (entry_survey_records if consumer == 'entry-survey' else boundary_records)(inputs, result['reasons'])
        config = map_configuration(inputs, result['reasons'])
        result['maps'] = native_maps(inputs, rows, config, result['reasons'],
                                     allow_priors=allow_priors or consumer == 'entry-survey')
        result['native_requests'] = (native_requests(inputs, rows, result['reasons'])
                                     if consumer == 'prepare' else [])
        result['lidar_join'] = join_acquisitions(clouds, receipts, result['maps'], result['reasons'], direct=direct)
        result['verdict'] = 'not_evaluated' if result['reasons'] else 'PASS'
        calls = result['native_requests']
        responses = sum(call['response_received'] for call in calls)
        result['native_call_counts'] = dict(caller_recorded=len(calls), server_responses=responses,
                                          caller_only=len(calls)-responses)
        result['native_metrics_status'] = ('measured' if responses == len(calls) and responses else
                                           'partial' if responses else 'not_evaluated')
        result['native_metrics_reason'] = ('SERVER_OUTCOME_UNKNOWN_FOR_CALLER_TERMINALS' if len(calls) > responses else
            None if responses else 'ENTRY_SURVEY_BEFORE_PREPARE' if consumer == 'entry-survey' else
            'NO_RETAINED_NATIVE_LOCAL_CALLS')
    except (ValueError, KeyError, OSError, sqlite3.Error, TypeError, RuntimeError) as error:
        result['verdict'] = 'FAIL'
        result['reasons'].append(str(error))
    try:
        result['inputs'] = inputs.finish()
    except EvidenceError as error:
        result['verdict'] = 'FAIL'
        result['reasons'].append(str(error))
        result['inputs'] = inputs.files
    result['judge_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result['complete'] = result['verdict'] == 'PASS'
    result['reasons'] = list(dict.fromkeys(result['reasons']))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--run', type=Path)
    source.add_argument('--input', type=Path, help='JSON invocation {run, start_stamp_ns?, end_stamp_ns?}; for official CLI controls')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--start-stamp-ns', type=int)
    parser.add_argument('--end-stamp-ns', type=int)
    parser.add_argument('--consumer', choices=('prepare', 'entry-survey'), default='prepare')
    parser.add_argument('--allow-priors', action='store_true',
                        help='Admit identity-bound structural/verified evidence; legacy declarations still fail')
    args = parser.parse_args()
    run, start, end = args.run, args.start_stamp_ns, args.end_stamp_ns
    if args.input:
        require(args.input.stat().st_size <= 65536, 'INVOCATION_SIZE_LIMIT')
        options = json.loads(args.input.read_text())
        run = Path(options['run'])
        start, end = options.get('start_stamp_ns'), options.get('end_stamp_ns')
    result = analyze(run, start, end, consumer=args.consumer, allow_priors=args.allow_priors)
    if args.input:
        result['invocation_sha256'] = hashlib.sha256(args.input.read_bytes()).hexdigest()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps(dict(verdict=result['verdict'], reasons=result['reasons'], output=str(args.output))))
    return 0 if result['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
