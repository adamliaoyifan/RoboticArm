#!/usr/bin/env python3
"""Export observed packing decisions from offline evidence. Never issue motion."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import re
import subprocess
import sys
import time
import traceback

from luggage_description.container_geometry import normalize_descriptor
from luggage_description.frame_diagnostics import BoundaryContext
from luggage_mapping.snapshot import MapSnapshot, MapVolume, require_surface_volume_binding
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface

ROOT = Path(__file__).resolve().parents[2]
if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))

from research.packing_newton.cases import PackingCase, read_case, write_case
from research.packing_newton.cases.archive import SCHEMA, canonical, digest
from research.packing_newton.cases.fixtures import DIMENSIONS, RESOLUTION, SIZE, cells


def _validate(snapshot):
    from luggage_description.ros_frame_bindings.surfaces import surface_to_message
    from luggage_msgs.msg import SurfaceContractV2
    from rclpy.serialization import deserialize_message
    source = snapshot.source
    if source != snapshot.volume.source:
        raise ValueError('CASE_SOURCE_MISMATCH')
    require_surface_volume_binding(snapshot.surface, snapshot.volume)
    record = snapshot.surface.record()
    context = BoundaryContext('PACKING_CASE', source.producer, 'packing_case_export',
                              record['request_id'], source.scene_revision, 'container_link', '',
                              record['time_basis'], source.geometry_hash, source.map_revision)
    expected = surface_to_message(record, context)
    # Compare all typed fields while preserving the captured CDR and its padding.
    try:
        captured = deserialize_message(snapshot.surface.surface_cdr, SurfaceContractV2)
    except RuntimeError as error:
        raise ValueError('CASE_SURFACE_CDR_MISMATCH') from error
    if captured != expected:
        raise ValueError('CASE_SURFACE_CDR_MISMATCH')
    hull = json.loads(snapshot.surface.confirmation_json)['geometry_descriptor']
    if normalize_descriptor(hull).descriptor() != hull:
        raise ValueError('CASE_GEOMETRY_MISMATCH')


def _bind_request(cdr, source):
    if cdr:
        from luggage_msgs.srv import PrepareJointOperationV2
        from rclpy.serialization import deserialize_message
        request = deserialize_message(cdr, PrepareJointOperationV2.Request)
        if (request.expected_map_epoch != source.epoch or request.expected_map_revision != source.map_revision
                or request.geometry_hash != source.geometry_hash):
            raise ValueError('CASE_PREPARE_MAP_MISMATCH')


def _admission(store, identity, snapshot, scene):
    """Bind both original production objects to the captured lease and pose."""
    from luggage_packing.placement_volume_query import evidence_from_volume
    from luggage_planning.joint_operation.admission_replay import (
        digest as replay_digest, read_object, replay_record,
    )
    branch = read_object(store, identity)
    recorded = read_object(store, branch['snapshot_sha256'])
    if (recorded['map_source'] != asdict(snapshot.source)
            or recorded['confirmed_record_json'] != snapshot.surface.record_json
            or recorded['confirmation_json'] != snapshot.surface.confirmation_json
            or recorded['world_from_container'] != scene['world_from_container']
            or replay_digest(recorded['volume']) != replay_digest(evidence_from_volume(snapshot.volume))):
        raise ValueError('CASE_ADMISSION_MAP_MISMATCH')
    result = replay_record(branch, recorded)
    if result['parity'] is not True:
        raise ValueError('CASE_ADMISSION_PARITY_MISMATCH')
    return branch, recorded


def write_snapshot(path, snapshot, *, case_id, session, tick, scene,
                   robot_state=None, measurement=None, suction_domain=None, budget=None,
                   configuration=None, versions=None, prepare_request_cdr=b'', admission=None):
    """Return the case digest. Admission is an optional (store, replay_sha256)."""
    _validate(snapshot)
    source, volume, surface = snapshot.source, snapshot.volume, snapshot.surface
    _bind_request(prepare_request_cdr, source)
    hull = json.loads(surface.confirmation_json)['geometry_descriptor']
    scene = {'geometry_descriptor': hull, **scene}
    inputs = dict(robot_state=robot_state, measurement=measurement, suction_domain=suction_domain,
                  budget=budget, configuration=configuration, versions=versions)
    missing = [name for name, value in inputs.items() if value is None]
    if not prepare_request_cdr:
        missing.append('prepare_request_cdr')
    identity = None
    if admission is not None:
        store, identity = admission
        branch, recorded = _admission(store, identity, snapshot, scene)
    else:
        missing.append('admission')
    header = dict(schema=SCHEMA, case_id=case_id, session=session, tick=tick, epoch=source.epoch,
                  revision=source.map_revision, clock_domain=source.clock_domain, source=asdict(source),
                  scene=scene, scene_sha256=digest(canonical(scene)), inputs=inputs, missing=missing,
                  admission_sha256=identity,
                  volume=dict(resolution_m=volume.resolution_m, origin_container=volume.origin_container,
                              dimensions_xyz=volume.dimensions_xyz, cargo_geometry_json=volume.cargo_geometry_json,
                              cargo_sensor_free_indices=volume.cargo_sensor_free_indices))
    case = PackingCase(canonical(header), surface.record_json, surface.confirmation_json, surface.surface_cdr,
                       volume.states, bytes(volume.active), volume.evidence_sources, prepare_request_cdr)
    case_digest = write_case(path, case)
    if admission is not None:
        from luggage_planning.joint_operation.admission_replay import AdmissionReplayStore
        exported = AdmissionReplayStore(Path(path) / 'admission')
        if exported.put(recorded) != branch['snapshot_sha256'] or exported.put(branch) != identity:
            raise ValueError('CASE_ADMISSION_DIGEST_MISMATCH')
    return case_digest


def _restore(path, case):
    header = case.metadata
    source = OperationMapSource(**header['source'])
    _bind_request(case.prepare_request_cdr, source)
    grid = header['volume']
    volume = MapVolume(source, grid['resolution_m'], tuple(grid['origin_container']),
                       tuple(grid['dimensions_xyz']), case.states, tuple(map(bool, case.active)),
                       case.evidence_sources, tuple(grid['cargo_geometry_json']),
                       tuple(grid['cargo_sensor_free_indices']))
    surface = ConfirmedSurface(case.record_json, case.surface_cdr, case.confirmation_json)
    snapshot = MapSnapshot(source, surface, volume)
    _validate(snapshot)
    if header['admission_sha256'] is not None:
        _admission(Path(path) / 'admission', header['admission_sha256'], snapshot, header['scene'])
    return snapshot


def read_snapshot(path) -> MapSnapshot:
    return _restore(path, read_case(path))


def synthetic_snapshot(name):
    """Construct T with the Humble observer owner's surface and CDR conversion."""
    from luggage_description.container_geometry import cuboid_from_inner_size
    from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
    grid = cells(name)
    descriptor = cuboid_from_inner_size(SIZE, floor_z=.53).descriptor()
    settings = dict(fixture='T', descriptor=descriptor, resolution_m=RESOLUTION)
    config = ObserverConfiguration(canonical(descriptor), RESOLUTION, digest(canonical(settings)),
                                   grid.shape[::-1])
    identity = dict(epoch=1, map_revision=7, observed_revision=9, last_integrated_stamp_ns=12_000_000_000,
                    geometry_hash=descriptor['geometry_hash'], config_digest=config.config_digest,
                    clock_domain='ros')
    columns = []
    nz, ny, nx = grid.shape
    for y in range(ny):
        for x in range(nx):
            values = grid[:, y, x]
            occupied = (values == 2).nonzero()[0]
            top = descriptor['floor_z'] + (int(occupied[-1]) + 1) * RESOLUTION if occupied.size else 0.
            columns.append(dict(x=x, y=y, active_count=nz, known_count=int(values.astype(bool).sum()),
                                has_occupied=bool(occupied.size), top_z=top))
    return assemble_snapshot(config, identity, 2, columns, grid.tobytes(),
                             scene_revision='synthetic-T', request_id=name)


def _capture_admission(out, snapshot):
    from luggage_planning.joint_operation.admission_replay import AdmissionReplayStore, pose_record
    from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
    from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
    world = Transform((0., 0., 0.), (0., 0., 0., 1.))
    geometry = freeze_geometry(DIMENSIONS, (0., 0., DIMENSIONS[2]/2), (1., 0., 0., 0.),
                               EnvelopeLimits(0., (0., 0., 0.), (0., 0.), 0.))
    store = AdmissionReplayStore(out / 'original', request_id='T-admission')
    gate = BoundPlacementAdmission(snapshot.surface, snapshot.volume, world,
                                   release_gap_m=.05, replay_store=store)
    # Deliberate overlap with the observed plateau. Preserve the first refusal.
    floor = snapshot.volume.origin_container[2]
    target = Transform((0., 0., floor + DIMENSIONS[2]/2), (0., 0., 0., 1.))
    result = gate.check(geometry, target)
    return pose_record(world), (store.directory, result['replay_sha256']), result


def _inspect(path, physical_scene=None):
    from research.packing_newton.cases.verification import summary
    case = read_case(path)
    _restore(path, case)
    report = summary(case)
    if physical_scene is not None:
        from research.packing_newton.cases.physical import read_physical_scene
        read_physical_scene(physical_scene, case)
        report.update(stage='physical_reconstruction', physical_reconstruction='inputs_present')
    return report


def _verify_one(entry, data_root, out, report):
    from research.packing_newton.cases.verification import (
        check_reread, require_recording_identity, summary, timed_roundtrips,
    )
    params = {key: entry[key] for key in ('case_id', 'session', 'tick')}
    kind = entry['kind']
    started = time.perf_counter()
    if kind == 'bag':
        report['backend'] = 'observer'
        require_recording_identity(entry['case_id'], entry.get('sha256', {}))
        if data_root is None:
            raise FileNotFoundError('CASE_DATA_ROOT_REQUIRED')
        from packing_case_bag import rebuild_snapshot
        snapshot, evidence = rebuild_snapshot(entry, data_root=data_root, out=out)
        report['capture'] = evidence
        require_recording_identity(entry['case_id'], evidence['scene'].get('sha256', {}))
        if (type(evidence['integrated_frames']) is not int or evidence['integrated_frames'] < 1
                or snapshot.source.observed_revision < 1 or snapshot.source.producer != 'observer'):
            raise ValueError('CASE_NO_VALID_INTEGRATION')
        params['scene'] = evidence['scene']
    elif kind in ('fixture', 'admission'):
        report['backend'] = 'synthetic_observer'
        name = 'flat' if kind == 'admission' else entry['name']
        snapshot = synthetic_snapshot(name)
        params.update(scene=dict(fixture='T', name=name), measurement=dict(dimensions_wdh=DIMENSIONS))
        if kind == 'admission':
            world, reference, result = _capture_admission(out, snapshot)
            params['scene']['world_from_container'] = world
            params['admission'] = reference
            report['expected'] = dict(accepted=False, reason='edge_occupied_overlap')
            if report['expected'] != {k: result[k] for k in ('accepted', 'reason')}:
                raise ValueError('CASE_EXPECTED_OVERLAP_REJECTION')
    else:
        raise ValueError('CASE_KIND_UNKNOWN')
    report['capture_s'] = time.perf_counter() - started
    path = out / 'case'
    started = time.perf_counter()
    report['case_sha256'] = write_snapshot(path, snapshot, **params)
    report['export_s'] = time.perf_counter() - started
    case = read_case(path)
    original = summary(case)
    if _restore(path, case) != snapshot:
        raise ValueError('CASE_ROUNDTRIP_MISMATCH')
    command = [sys.executable, str(Path(__file__).resolve()), 'inspect', '--case', str(path)]
    report['reread_command'] = command
    started = time.perf_counter()
    process = subprocess.run(command, text=True, capture_output=True)
    (out / 'reread.json').write_text(process.stdout)
    report['reread_s'] = time.perf_counter() - started
    if process.returncode:
        raise ValueError('CASE_REREAD_FAILED ' + process.stderr[-1000:])
    report.update(check_reread(path, original, json.loads(process.stdout)))
    if report['changed_fields']:
        raise ValueError('CASE_REREAD_MISMATCH')
    if kind == 'admission':
        output = out / 'admission.json'
        command = [sys.executable, str(ROOT / 'scripts/production/replay_placement_admission.py'),
                   '--store', str(path / 'admission'), '--sha256', report['admission_sha256'],
                   '--output', str(output)]
        report['replay_command'] = command
        process = subprocess.run(command, text=True, capture_output=True)
        if process.returncode:
            raise ValueError('CASE_REPLAY_FAILED ' + process.stderr[-1000:])
        actual = report['replay'] = json.loads(output.read_text())
        if (actual['parity'] is not True or report['expected'] !=
                {k: actual[k] for k in ('accepted', 'reason')}):
            raise ValueError('CASE_ADMISSION_PARITY_MISMATCH')
    if kind == 'bag' or entry.get('probe') is True:
        timing = timed_roundtrips(out, snapshot, lambda p: write_snapshot(p, snapshot, **params), read_snapshot)
        report['roundtrips'] = timing
        if timing['p95_s'] > timing['limit_s']:
            raise ValueError('CASE_P95_EXCEEDED')


def _verify(args):
    args.out.mkdir(parents=True, exist_ok=False)
    raw = args.manifest.read_bytes()
    (args.out / 'input.json').write_bytes(raw)
    manifest = json.loads(raw)
    if manifest.get('schema') != 'packing_case_export_v1' or not manifest.get('cases'):
        raise ValueError('CASE_EXPORT_MANIFEST_INVALID')
    root = args.data_root or manifest.get('data_root')
    cases = []
    report = dict(command=[sys.executable, *sys.argv], manifest_sha256=digest(raw),
                  cases=cases, data_root=str(root) if root else None)
    seen = {'input.json', 'result.json'}
    for entry in manifest['cases']:
        identifier = entry['case_id']
        if (not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]*', identifier) or identifier in seen):
            raise ValueError('CASE_ID_INVALID_OR_DUPLICATE')
        seen.add(identifier)
        out = args.out / identifier
        out.mkdir()
        result = dict(case_id=identifier, kind=entry['kind'])
        cases.append(result)
        try:
            _verify_one(entry, Path(root) if root else None, out, result)
            result['status'] = 'pass'
        except Exception as error:
            (out / 'failure.log').write_text(traceback.format_exc())
            result.update(status='not_evaluated' if isinstance(error, (FileNotFoundError, ImportError))
                          else 'fail', failure=type(error).__name__, reason=str(error))
        (out / 'result.json').write_bytes(canonical(result) + b'\n')
    report['passed'] = all(c['status'] == 'pass' for c in cases)
    report['coverage'] = {name: next((c['status'] for c in cases if c['case_id'] == name
                                      and c['kind'] == kind), 'not_evaluated')
                          for name, kind in [('R5', 'bag'), ('R6', 'bag'), ('T-admission', 'admission')]}
    report['live_status'] = ('fail' if 'fail' in report['coverage'].values() else
                             'not_evaluated' if 'not_evaluated' in report['coverage'].values() else 'pass')
    (args.out / 'result.json').write_bytes(canonical(report) + b'\n')
    print(json.dumps(dict(passed=report['passed'], live_status=report['live_status'],
                          coverage=report['coverage'],
                          result=str(args.out / 'result.json'))))
    return 0 if report['passed'] else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    verify = commands.add_parser('verify')
    verify.add_argument('pr', choices=['C1', 'C2'])
    verify.add_argument('--manifest', type=Path, required=True)
    verify.add_argument('--out', type=Path, required=True)
    verify.add_argument('--data-root', type=Path)
    inspect = commands.add_parser('inspect')
    inspect.add_argument('--case', type=Path, required=True)
    inspect.add_argument('--physical-scene', type=Path)
    args = parser.parse_args()
    try:
        if args.command == 'verify':
            if args.pr == 'C2':
                from research.packing_newton.reconstruction.verify import verify as verify_reconstruction
                return verify_reconstruction(args, _restore)
            return _verify(args)
        print(canonical(_inspect(args.case, args.physical_scene)).decode())
        return 0
    except (ValueError, TypeError, OSError, KeyError) as error:
        print(json.dumps(dict(failure=type(error).__name__, reason=str(error))), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
