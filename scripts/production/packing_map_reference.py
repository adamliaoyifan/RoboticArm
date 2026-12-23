#!/usr/bin/python3
"""Reintegrate synthetic first returns into O and rejudge two next-box forks."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import subprocess
import sys
from time import perf_counter
import traceback

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from packing_case_export import write_snapshot
from research.packing_newton.cases.archive import canonical, digest
from research.packing_newton.sensors.decisions import (
    VIEWS, Measurement, admit_next, check_forks, compare_maps, volume_counts,
)
from research.packing_newton.sensors.handoff import ACTIONS, export_reference, read_fixture, read_rays
from research.packing_newton.sensors.observer.capture import capture, prepare


def _world(job):
    context, scene, measurement, action, frames, out, reference = job
    began = perf_counter()
    out.mkdir()
    report = dict(action=action, passed=False, views=[], backend='installed uld_occ_observer')
    try:
        parent = None
        snapshots = capture(context, frames, out / 'observer', ray_store=out.parent / '.observer-rays')
        for tick, (name, frame, snapshot) in enumerate(zip(VIEWS, frames, snapshots, strict=True), 1):
            source = snapshot.source
            if source.epoch != '1' or source.observed_revision != tick:
                raise ValueError(f'N4_OBSERVATION_LIFECYCLE: epoch={source.epoch}, '
                                 f'revision={source.observed_revision}, expected=1/{tick}')
            if source.last_integrated_stamp_ns != frame.stamp_ns or snapshot.volume.cargo_geometry_json:
                raise ValueError('N4_EXPECTED_FRESH_SENSOR_ONLY_MAP')
            case = out / name
            admission = None
            if name == 'return' and action in ('F3-open', 'F3-blocked'):
                store = out / 'admission'
                report['next'] = decision = admit_next(snapshot, measurement, store)
                report['target_cells'] = volume_counts(snapshot, measurement)
                admission = store, decision['replay_sha256']
            fingerprint = write_snapshot(case, snapshot, case_id=action, session='synthetic-N4',
                                         tick=tick, scene=scene, admission=admission)
            view = dict(stage=name, stamp_ns=frame.stamp_ns, observed_revision=source.observed_revision,
                        map_revision=source.map_revision, content_sha256=source.content_sha256,
                        parent_case_sha256=parent, case_sha256=fingerprint)
            report['views'].append(view)
            if reference:
                view['comparison'] = compare_maps(reference / name, case)
                if not view['comparison']['passed']:
                    raise ValueError('N4_OBSERVATION_MISMATCH')
            parent = fingerprint
        if reference:
            prior = json.loads((reference / 'result.json').read_bytes())
            if not prior['passed'] or prior['action'] != action or len(prior['views']) != len(VIEWS):
                raise ValueError('N4_REFERENCE_INCOMPLETE')
            for key in ('accepted', 'reason', 'support_ratio'):
                if prior.get('next', {}).get(key) != report.get('next', {}).get(key):
                    raise ValueError('N4_ADMISSION_MISMATCH:' + key)
        report['passed'] = True
    except Exception as error:
        report.update(reason=str(error), traceback=traceback.format_exc())
    finally:
        report['elapsed_s'] = perf_counter()-began
        (out / 'result.json').write_bytes(canonical(report))
    return report


def run(args, report):
    if args.replay:
        manifest, reference = args.manifest, args.manifest.parent
        previous = json.loads((reference / 'result.json').read_bytes())
        if (not previous['passed'] or previous['scope'] != 'reference'
                or previous['sensor_manifest_sha256'] != digest(manifest.read_bytes())):
            raise ValueError('N4_INVALID_REFERENCE')
    else:
        export_reference(args.manifest, args.out)
        manifest, reference = args.out / 'input.json', None
    report['sensor_manifest_sha256'] = digest(manifest.read_bytes())
    rays = read_rays(manifest, args.replay)
    if set(rays) != set(ACTIONS):
        raise ValueError('N4_INCOMPLETE_RAYS')
    fixture = read_fixture(manifest)
    measurement = Measurement.from_fixture(fixture)
    context = prepare(fixture['scene'], args.out / 'build')
    # The map worker receives rays, scene calibration and the independent next
    # measurement. It has no access to any earlier or later simulated poses.
    jobs = [(context, fixture['scene'], measurement, key, rays[key], args.out / key,
             reference / key if reference else None) for key in ACTIONS]
    if args.workers == 1:
        rows = list(map(_world, jobs))
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            rows = list(pool.map(_world, jobs))
    report['worlds'] = worlds = {row['action']: row for row in rows}
    if not all(row['passed'] for row in rows):
        raise ValueError('N4_WORLD_FAILED')
    check_forks(worlds)
    initial = compare_maps(args.out / 'F3-open/initial', args.out / 'F3-blocked/initial')
    report['common_initial_map'] = initial
    if not initial['passed']:
        raise ValueError('N4_INITIAL_MAP_MISMATCH')
    report['passed'] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--replay', type=Path, help='completed installed verify N4 output')
    parser.add_argument('--workers', type=int, default=1, choices=range(1, len(ACTIONS)+1))
    args = parser.parse_args()
    if args.out.exists():
        parser.error('choose a fresh output directory')
    args.out.mkdir(parents=True)
    start = perf_counter()
    root = Path(__file__).resolve().parents[2]
    def git(*parts):
        return subprocess.check_output(['git', *parts], cwd=root, text=True).strip()
    report = dict(scope='comparison' if args.replay else 'reference', passed=False, command=sys.argv,
                  workers=args.workers, site_status='not_evaluated', performance='not_evaluated',
                  backend='synthetic first returns + Humble O + bound admission',
                  revision=git('rev-parse', 'HEAD'),
                  dirty_count=len(git('status', '--porcelain', '-uall').splitlines()))
    try:
        run(args, report)
    except Exception as error:
        report.update(reason=str(error), traceback=traceback.format_exc())
    finally:
        report['elapsed_s'] = perf_counter()-start
        (args.out / 'result.json').write_bytes(canonical(report))
        print(json.dumps(dict(passed=report['passed'], reason=report.get('reason'),
                              scope=report['scope'], site_status=report['site_status'],
                              result=str(args.out / 'result.json'))))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
