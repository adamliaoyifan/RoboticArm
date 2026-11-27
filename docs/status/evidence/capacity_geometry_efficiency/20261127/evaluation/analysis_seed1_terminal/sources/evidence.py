"""Read and verify recorded boundaries without creating ROS nodes."""
import gzip
import hashlib
import importlib
import json
from pathlib import Path
import sys
import tarfile


def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def sha256(raw):
    return hashlib.sha256(raw).hexdigest()


def unpack_source(run, destination, workspace):
    """Hash every archived file; import replay kernels only from that archive."""
    receipt = read_json(run / 'build_receipt.json')
    binding = []
    with tarfile.open(run / 'runtime_sources.tar.gz') as archive:
        for member in archive.getmembers():
            if not member.isfile():
                continue
            relative = Path(member.name)
            if relative.is_absolute() or '..' in relative.parts:
                raise ValueError('unsafe source archive path')
            raw = archive.extractfile(member).read()
            digest = sha256(raw)
            current = workspace / relative
            binding.append(dict(path=member.name, archive_sha256=digest,
                receipt_sha256=receipt['source_after'].get(member.name),
                current_sha256=sha256(current.read_bytes()) if current.is_file() else None))
            if relative.suffix in ('.py', '.yaml', '.srdf', '.urdf', '.xacro'):
                target = destination / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(raw)
    for package in ('luggage_description', 'luggage_perception', 'luggage_mapping',
                    'luggage_packing', 'luggage_planning', 'st09_contracts'):
        sys.path.insert(0, str(destination / 'src' / package))
    return binding


def raw_record(directory, row):
    stored = (directory / row['file']).read_bytes()
    if 'stored_sha256' in row and sha256(stored) != row['stored_sha256']:
        raise ValueError('stored hash mismatch: ' + str(directory / row['file']))
    raw = gzip.decompress(stored) if row['file'].endswith('.gz') else stored
    if sha256(raw) != row['sha256'] or len(raw) != row['bytes']:
        raise ValueError('raw hash/size mismatch: ' + str(directory / row['file']))
    return raw


def decode(raw, ros_type):
    from rclpy.serialization import deserialize_message
    if isinstance(ros_type, str):
        module, name = ros_type.rsplit('.', 1)
        ros_type = getattr(importlib.import_module(module), name)
    return deserialize_message(raw, ros_type)


def driver_message(run, row):
    return decode(raw_record(run / 'driver', row), row['ros_type'])


def boundary_rows(run):
    path = run / 'runtime/prepare/boundaries.jsonl'
    return [json.loads(line) for line in path.read_text().splitlines()]


def split_requests(rows):
    groups = []
    for row in rows:
        if row['boundary'] == 'prepare_request':
            groups.append([])
        if groups:
            groups[-1].append(row)
    return groups


def boundary_message(run, row, ros_type):
    return decode(raw_record(run / 'runtime/prepare', row), ros_type)


def reconstruct_map(run, rows, plan, request):
    from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot, identity_record, admit_response
    from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReadCells
    config_dir = next((run / 'runtime/map_owner').iterdir())
    config = ObserverConfiguration.load(config_dir / 'geometry.yaml', config_dir / 'observer.yaml')
    lease_row = next(row for row in rows if row['boundary'] == 'observer_get_snapshot_response')
    lease = boundary_message(run, lease_row, GetSnapshot.Response)
    identity = identity_record(lease.identity)
    columns, states = [], []
    for row in rows:
        name = row['boundary']
        if name not in ('observer_read_surface_response', 'observer_read_cells_response'):
            continue
        kind = ReadSurface.Response if name == 'observer_read_surface_response' else ReadCells.Response
        message = boundary_message(run, row, kind)
        if identity_record(message.identity) != identity:
            continue  # Finalization may capture a later map; never mix its pages.
        admit_response(message, identity, lease.validity.generation)
        if name == 'observer_read_cells_response':
            states.extend(message.states)
        else:
            fields = ('x', 'y', 'active_count', 'known_count', 'has_occupied', 'top_z')
            columns.extend(dict(zip(fields, values)) for values in zip(*(getattr(message, f) for f in fields)))
    snapshot = assemble_snapshot(config, identity, lease.validity.generation, columns, states,
        scene_revision=plan.scene_revision, request_id=request.request_id)
    assert snapshot.source.map_revision == request.expected_map_revision
    return snapshot, config


def execution_json(directory, suffix):
    return [(path.name, json.loads(gzip.decompress(path.read_bytes())))
            for path in sorted(directory.glob('*_' + suffix + '.json.gz'))]


def interval_union(intervals):
    """Measure covered time once, including nested and overlapping intervals."""
    merged = []
    for start, end in sorted(intervals):
        if end < start:
            raise ValueError('reversed interval')
        if merged and start <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    return sum(end-start for start, end in merged)


def native_events(run, rows):
    from luggage_msgs.srv import (CheckGraspLocalPaths, PlanSnapshotJointPathV2,
                                 RefineSnapshotToolTargetV2, ValidateRouteV2)
    kinds = dict(local=CheckGraspLocalPaths, connection=PlanSnapshotJointPathV2,
                 aperture_ik=RefineSnapshotToolTargetV2, atlas_ik=RefineSnapshotToolTargetV2,
                 certification=ValidateRouteV2)
    pending, events = {}, []
    for row in rows:
        name, direction = row['boundary'].rsplit('_', 1)
        if name not in kinds:
            continue
        if direction == 'request':
            if name in pending:
                raise ValueError('native request overlap without identity: ' + name)
            pending[name] = row
        elif direction == 'response':
            start = pending.pop(name)
            request = boundary_message(run, start, kinds[name].Request)
            response = boundary_message(run, row, kinds[name].Response)
            assert request.request_id == response.request_id
            event = dict(kind=name, request_id=request.request_id, request_file=start['file'], response_file=row['file'],
                start_monotonic_s=start['monotonic_ns']/1e9, end_monotonic_s=row['monotonic_ns']/1e9,
                elapsed_host_s=(row['monotonic_ns']-start['monotonic_ns'])/1e9)
            for field in ('reason', 'complete', 'success', 'elapsed_s', 'all_valid', 'result', 'detail'):
                if hasattr(response, field):
                    event[field] = getattr(response, field)
            if hasattr(response, 'diagnostics_json'):
                event['diagnostics'] = json.loads(response.diagnostics_json or '{}')
            if hasattr(response, 'leg_results'):
                event['leg_results'] = [dict(edge_id=leg.edge_id, valid=leg.valid, reason=leg.reason,
                    detail=leg.detail, first_invalid_sample=leg.first_invalid_sample, n_samples=leg.n_samples)
                    for leg in response.leg_results]
            events.append(event)
    if pending:
        raise ValueError('missing native responses: ' + ','.join(pending))
    return events
