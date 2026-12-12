"""CPU scaling from three pre-placement LiDAR views to readable native O snapshots."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
import os
from pathlib import Path
import resource
from statistics import median
import subprocess
import sys
from time import perf_counter

from ...cases.archive import canonical, digest
from ..handoff import read_fixture, read_worlds
from ..render import render_world
from .capture import capture_native, prepare


WIDTHS = (1, 4, 8, 16, 32)
FRAMES = 3
PAYLOADS = ('rays.bin', 'voxels.bin', 'columns.tsv')


def schedule(tune):
    return [(layout, order, seed) for seed in (range(32, 36) if tune else range(32))
            for order in ('A', 'B') for layout in ('F0', 'F1', 'F2', 'F3')]


def _capture(job):
    context, scene, key, folder, expected = job
    start = perf_counter()
    frames = render_world(scene)
    emitted = perf_counter()
    identities = capture_native(context, frames, folder)
    ready = perf_counter()
    data = [folder / str(i) / name for i in range(FRAMES) for name in PAYLOADS]
    fingerprints = [digest(path.read_bytes()) for path in data]
    content = digest(canonical([identities, fingerprints]))
    row = dict(key=key, content=content, rays_s=emitted-start, observer_s=ready-emitted,
               check_s=perf_counter()-ready, payloads=fingerprints)
    (folder / 'measurement.json').write_bytes(canonical(row))
    if expected is not None:
        if content != expected:
            raise ValueError(f'N4_PREPLACEMENT_MISMATCH at {folder}')
        # Every other copy has been verified against the retained per-layout control.
        for path in data:
            path.unlink()
    return row


def run_trial(manifest, context, folder, width, tune, expected):
    start = perf_counter()
    # Q's displacement occurs after these three pre-placement observations.
    # Recompute every view with an independent store, including identical seeds.
    scenes = {k[:2]: replace(w, settled=w.before)
              for k, w in read_worlds(manifest).items() if k != 'F3-blocked'}
    slots = schedule(tune)
    jobs = [(context, scenes[key[0]], key, folder / '-'.join(map(str, key)), expected.get(key[0]))
            for key in slots]
    decoded = perf_counter()
    with ProcessPoolExecutor(max_workers=width) as pool:
        rows = list(pool.map(_capture, jobs))
    for key, row in zip(slots, rows, strict=True):
        if expected.setdefault(key[0], row['content']) != row['content']:
            raise ValueError(f'N4_INCONSISTENT_OBSERVATION at {key}')
    (folder / 'worlds.json').write_bytes(canonical(rows))
    elapsed = perf_counter()-start
    report = dict(folder=folder.name, workers=width, tune=tune, worlds=len(slots),
                  frames=FRAMES*len(slots), elapsed_s=elapsed, decode_s=decoded-start,
                  frames_per_s=FRAMES*len(slots)/elapsed, content=expected,
                  largest_child_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,
                  parent_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    (folder / 'result.json').write_bytes(canonical(report))


def measure(manifest, context, folder, width, tune, expected):
    folder.mkdir()
    env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    args = [sys.executable, '-m', __spec__.name, '--manifest', str(manifest), '--out', str(folder),
            '--workers', str(width)]
    if tune:
        args.append('--tune')
    from dataclasses import asdict
    setup = dict(context={k: str(v) if isinstance(v, Path) else v for k, v in asdict(context).items()},
                 expected=expected)
    (folder / 'setup.json').write_bytes(canonical(setup))
    with (folder / 'console.log').open('x') as log, (folder / 'load.jsonl').open('x') as samples:
        started = perf_counter()
        with subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, env=env) as process:
            while process.poll() is None:
                cores = [s for s in Path('/proc/stat').read_text().splitlines() if s.startswith('cpu')]
                print(json.dumps(dict(elapsed_s=perf_counter()-started, cpu_jiffies=cores)),
                      file=samples, flush=True)
                try:
                    process.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    pass
        if process.returncode:
            raise RuntimeError(f'failed N4 trial, see {folder}')
    report = json.loads((folder / 'result.json').read_bytes())
    report['process_s'] = perf_counter()-started
    print(folder.name, round(report['frames_per_s'], 3), flush=True)
    return report


def assess(single, parallel):
    if len(single) != 5 or len(parallel) != 5:
        return dict(status='not_evaluated')
    ratio = median(parallel)/median(single)
    spread = max((max(r)-min(r))/median(r) for r in (single, parallel))
    status = 'not_evaluated' if spread > .30 else ('pass' if ratio >= 1.5 else 'fail')
    return dict(status=status, speedup=ratio, relative_range=spread, single=single, parallel=parallel)


def campaign(manifest, out):
    out.mkdir(parents=True)
    context = prepare(read_fixture(manifest)['scene'], out / 'build')
    # Retain one complete triplet per layout. No scoring data is used for calibration.
    controls = out / 'controls'
    controls.mkdir()
    expected = {}
    for key, world in read_worlds(manifest).items():
        if key != 'F3-blocked':
            row = _capture((context, replace(world, settled=world.before),
                            (key[:2], 'A', 32), controls / key, None))
            expected[key[:2]] = row['content']
    tuning = {w: [] for w in WIDTHS}
    for n in range(3):
        for w in WIDTHS:
            tuning[w].append(measure(manifest, context, out / f'tune-{w}-{n}', w, True, expected))
    width = max(WIDTHS[1:], key=lambda w: (median(v['frames_per_s'] for v in tuning[w]), -w))
    trials = []
    for n in range(5):
        for w in (1, width):
            trials.append(measure(manifest, context, out / f'score-{w}-{n}', w, False, expected))
    summary = assess(*([r['frames_per_s'] for r in trials if r['workers'] == w] for w in (1, width)))
    report = dict(summary=summary, selected=width, trials=trials, tuning=tuning,
                  sensor_sha256=digest(manifest.read_bytes()), command=sys.argv, device='cpu',
                  cpu_affinity=sorted(os.sched_getaffinity(0)))
    (out / 'summary.json').write_bytes(canonical(report))
    print(json.dumps(summary))
    return 0 if summary['status'] == 'pass' else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--workers', type=int, choices=WIDTHS, help=argparse.SUPPRESS)
    parser.add_argument('--tune', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.workers:
        from .capture import CaptureContext
        setup = json.loads((args.out / 'setup.json').read_bytes())
        for key in ('geometry', 'config', 'executable'):
            setup['context'][key] = Path(setup['context'][key])
        run_trial(args.manifest, CaptureContext(**setup['context']), args.out,
                  args.workers, args.tune, setup['expected'])
        return 0
    return campaign(args.manifest, args.out)


if __name__ == '__main__':
    sys.exit(main())
