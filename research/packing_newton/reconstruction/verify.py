"""C2-OFFLINE. Fit and score synthetic scans. Report C1 maps as diagnostics only."""
import json
from pathlib import Path
import statistics
import sys
import time
import traceback

from ..cases import read_case
from ..cases.archive import canonical, digest
from ..cases.verification import require_recording_identity
from .geometry import check_targets, checked_hull, measure_errors
from .survey import diagnose_recording, reconstruct, sample_fixture


FIXTURES = Path(__file__).resolve().parents[1] / 'fixtures'


def _roundtrip(out, destination, transform, hashes, fixture, bodies):
    started = time.perf_counter()
    reconstruction = reconstruct(out / 'survey.npz', out / 'gauges.json', transform, **hashes)
    fitted = time.perf_counter()
    raw = canonical(reconstruction)
    destination.write_bytes(raw)
    saved = destination.read_bytes()
    if saved != raw:
        raise ValueError('C2_ROUNDTRIP_MISMATCH')
    errors = measure_errors(fixture, bodies, json.loads(saved)['objects'])
    finished = time.perf_counter()
    timing = dict(read_fit_s=fitted-started, write_validate_s=finished-fitted, total_s=finished-started)
    return digest(saved), errors, timing


def _fit(name, manifest, gauges, out, row):
    fixture, bodies = manifest['fixtures'][name], manifest['bodies']
    transform = manifest['scene']['world_from_container']
    scan = out / 'survey.npz'
    sample_fixture(scan, fixture, bodies, transform, manifest['survey']['samples_per_edge'])
    gauge_file = out / 'gauges.json'
    gauge_file.write_bytes(canonical(dict(gauges, measurements=gauges['measurements'][name])))
    hashes = dict(scan_hash=digest(scan.read_bytes()), gauge_hash=digest(gauge_file.read_bytes()))
    row.update(input_sha256=hashes, samples_per_edge=manifest['survey']['samples_per_edge'])
    schedule = manifest['schedule']
    # Retain the first reconstruction and only timings for identical repetitions.
    times = row['timings'] = []
    repeats = 1 if name == 'F0' else schedule['cold'] + schedule['warmup'] + schedule['samples']
    for index in range(repeats):
        destination = out / ('reconstruction.json' if index == 0 else 'repeat.json')
        identity, errors, timing = _roundtrip(out, destination, transform, hashes, fixture, bodies)
        times.append(timing)
        if not index:
            row.update(reconstruction_sha256=identity, errors=errors)
            if any(e['center_m'] > .0001 or e['max_edge_m'] > .0001 or e['angle_deg'] > .01
                   for e in errors.values()):
                raise ValueError('C2_ROUNDTRIP_TOLERANCE')
        elif identity != row['reconstruction_sha256']:
            raise ValueError('C2_NONDETERMINISTIC_RECONSTRUCTION')
        else:
            destination.unlink()
    if repeats == 1:
        return
    samples = [t['total_s'] for t in times[-schedule['samples']:]]
    median = statistics.median(samples)
    span = max(samples) - min(samples)
    row['performance'] = dict(cold_s=times[0]['total_s'], warmup_s=times[1]['total_s'],
                              samples_s=samples, median_s=median, range_s=span)
    if span > schedule['spread_fraction'] * median:
        row.update(status='not_evaluated', reason='C2_TIMING_SPREAD')
    elif median > schedule['limit_s']:
        raise ValueError('C2_TIMING_LIMIT')


def _diagnose(name, root, restore, out, row):
    if root is None:
        raise FileNotFoundError('C2_DATA_ROOT_REQUIRED')
    path = root / name / 'case'
    case = read_case(path)
    if (case.metadata['case_id'] != name or case.metadata['source']['producer'] != 'observer'
            or case.metadata['source']['observed_revision'] < 1):
        raise ValueError('C2_RECORDING_IDENTITY')
    require_recording_identity(name, case.metadata['scene']['sha256'])
    restore(path, case)  # C1 owner checks CDR and the production lease binding.
    diagnosis = diagnose_recording(case)
    data = canonical(diagnosis)
    (out / 'diagnostics.json').write_bytes(data)
    row.update(diagnostics_sha256=digest(data), **{k: diagnosis[k] for k in
               ('case_sha256', 'observed', 'missing', 'physical_reconstruction')})


def verify(args, restore):
    args.out.mkdir(parents=True, exist_ok=False)
    raw = args.manifest.read_bytes()
    (args.out / 'input.json').write_bytes(raw)
    identity = digest(raw)
    if identity != (FIXTURES / 'manifest.sha256').read_text().split()[0]:
        raise ValueError('C2_MANIFEST_DIGEST')
    manifest = json.loads(raw)
    gauges = args.manifest.with_name('gauges.json').read_bytes()
    if digest(gauges) != manifest['survey']['gauge_sha256']:
        raise ValueError('C2_GAUGE_DIGEST')
    (args.out / 'gauges.json').write_bytes(gauges)
    hull = checked_hull(manifest)
    rows = []
    report = dict(scope='C2-OFFLINE', command=[sys.executable, *sys.argv],
                  manifest_sha256=identity, cases=rows,
                  data_root=str(args.data_root) if args.data_root else None, site_status='not_evaluated',
                  site_missing=['F1-F3 field surveys', 'independent rescans and physical measurements'])
    for name in [*manifest['fixtures'], *manifest['recordings']]:
        out = args.out / name
        out.mkdir()
        row = dict(case_id=name, backend='Humble CPU', physical_outcome='not_evaluated')
        rows.append(row)
        started = time.perf_counter()
        try:
            if name in manifest['recordings']:
                row['kind'] = 'archive_diagnostics'
                _diagnose(name, args.data_root, restore, out, row)
            else:
                row['kind'] = 'physics_input' if name in ('F4', 'F5') else 'synthetic_reconstruction'
                fixture = manifest['fixtures'][name]
                row['reference'] = fixture
                row['geometry'] = check_targets(hull, name, fixture, manifest['bodies'])
                if row['kind'] == 'synthetic_reconstruction':
                    _fit(name, manifest, json.loads(gauges), out, row)
            row.setdefault('status', 'pass')
        except Exception as error:
            (out / 'failure.log').write_text(traceback.format_exc())
            row.update(status='not_evaluated' if isinstance(error, (FileNotFoundError, ImportError))
                       else 'fail', failure=type(error).__name__, reason=str(error))
        row['wall_s'] = time.perf_counter() - started
        (out / 'result.json').write_bytes(canonical(row) + b'\n')
    report['passed'] = all(r['status'] == 'pass' for r in rows)
    (args.out / 'result.json').write_bytes(canonical(report) + b'\n')
    print(json.dumps(dict(offline_passed=report['passed'], site_status=report['site_status'],
                          coverage={r['case_id']: r['status'] for r in rows},
                          result=str(args.out / 'result.json'))))
    return 0 if report['passed'] else 2
