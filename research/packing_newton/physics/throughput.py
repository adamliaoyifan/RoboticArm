"""N3 paired, fixed-duration GPU releases. No policy or robot motion."""
import argparse
import json
import os
from pathlib import Path
import resource
import statistics
import subprocess
import sys
from time import perf_counter

import numpy as np

from . import ReleaseBatch, Trace, compare, load_actions, score
from .actions import STEPS
from .workload import schedule
from ..device import probe

WIDTHS = (1, 8, 32, 64, 128)
LIMIT_GIB = 28


def trial(manifest, out, width, tune):
    import warp as wp
    start = perf_counter()
    actions = load_actions(manifest)
    rows = schedule(tune)
    runtime = probe('cuda:0')
    decoded = perf_counter()
    models = {}
    batches = []
    with (out / 'worlds.jsonl').open('x') as stream:
        for offset in range(0, len(rows), width):
            group = rows[offset:offset+width]
            inputs = [row.action(actions) for row in group]
            topology = tuple(a.layout for a in inputs)
            init = 0.
            if topology not in models:
                models[topology] = ReleaseBatch(inputs)
                init = models[topology].timings['init_s']
            model = models[topology]
            traces = model.run(inputs)
            writing = perf_counter()
            for i, (row, action, trace) in enumerate(zip(group, inputs, traces, strict=True), offset):
                np.savez(out / f'{i}.npz', poses=trace.poses, speeds=trace.speeds,
                         contacts=trace.contacts)
                result = score(action, trace)
                print(json.dumps(dict(key=row.key, offset_mm=row.offset_mm, action=action.name,
                                      result=result), allow_nan=False), file=stream, flush=True)
            batches.append(dict(worlds=len(group), init_s=init, physics_s=model.timings['physics_s'],
                                transfer_s=model.timings['transfer_s'], score_write_s=perf_counter()-writing))
    elapsed = perf_counter()-start
    steps = len(rows) * STEPS
    report = dict(width=width, tune=tune, runtime=runtime, worlds=len(rows), steps=steps,
                  elapsed_s=elapsed, decode_probe_s=decoded-start, batches=batches,
                  steps_per_s=steps/elapsed,
                  physics_steps_per_s=steps/sum(b['physics_s'] for b in batches),
                  pool_peak_bytes=wp.get_mempool_used_mem_high(wp.get_device('cuda:0')),
                  rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    (out / 'run.json').write_text(json.dumps(report, indent=2) + '\n')


def load_trace(folder, index):
    with np.load(folder / f'{index}.npz', allow_pickle=False) as data:
        return Trace(data['poses'], data['speeds'], data['contacts'])


def compare_outputs(first, current, tune):
    def records(path):
        return [json.loads(line) for line in (path / 'worlds.jsonl').read_text().splitlines()]

    max_center = max_angle = 0.
    keys = ('success', 'failures', 'settled', 'supporters', 'next_open')
    for i, (row, a, b) in enumerate(zip(schedule(tune), records(first), records(current), strict=True)):
        if (a['key'] != row.key or b['key'] != row.key or a['action'] != b['action']
                or a['offset_mm'] != list(row.offset_mm) or b['offset_mm'] != list(row.offset_mm)):
            raise ValueError(f'input mismatch at {current}/{i}')
        delta = compare(load_trace(first, i), load_trace(current, i))
        if not delta['passed'] or any(a['result'][k] != b['result'][k] for k in keys):
            raise ValueError(f'divergence at {current}/{i} versus {first}/{i}: {delta}')
        max_center = max(max_center, delta['max_center_m'])
        max_angle = max(max_angle, delta['max_angle_deg'])
    return dict(max_center_m=max_center, max_angle_deg=max_angle)


def measure(manifest, out, width, tune, reference):
    out.mkdir()
    args = [sys.executable, '-I', '-m', 'packing_newton.physics.throughput',
            '--manifest', str(manifest), '--out', str(out), '--width', str(width)]
    if tune:
        args.append('--tune')
    samples = []
    with (out / 'process.log').open('x') as log, (out / 'host.jsonl').open('x') as host:
        start = perf_counter()
        with subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT) as proc:
            while proc.poll() is None:
                def query(option):
                    return subprocess.check_output(
                        ['nvidia-smi', option, '--format=csv,noheader,nounits'], text=True, timeout=10)
                gpu = query('--query-gpu=utilization.gpu,memory.used,temperature.gpu')
                for line in query('--query-compute-apps=pid,used_memory').splitlines():
                    pid, memory = line.split(',')
                    if int(pid) == proc.pid:
                        samples.append(int(memory))
                cores = [s for s in Path('/proc/stat').read_text().splitlines() if s.startswith('cpu')]
                print(json.dumps(dict(elapsed_s=perf_counter()-start, cpu_jiffies=cores,
                                      gpu_util_mib_c=gpu, process_peak_mib=max(samples, default=None))),
                      file=host, flush=True)
                try:
                    proc.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    pass
        if proc.returncode:
            raise RuntimeError(f'trial failed: {out}')
    result = json.loads((out / 'run.json').read_text())
    result.update(folder=out.name, process_peak_mib=max(samples, default=None), process_s=perf_counter()-start)
    if reference:
        result.update(compare_outputs(reference, out, tune))
    print(out.name, round(result['steps_per_s']), flush=True)
    return result


def assess(single, batch):
    rates = [[r['steps_per_s'] for r in group] for group in (single, batch)]
    trials = single + batch
    if any(len(group) != 5 for group in rates) or any(not r['process_peak_mib'] for r in trials):
        return dict(status='not_evaluated')
    ratio = statistics.median(rates[1])/statistics.median(rates[0])
    spread = max((max(v)-min(v))/statistics.median(v) for v in rates)
    peak = max(max(r['pool_peak_bytes']/2**30, r['process_peak_mib']/1024) for r in trials)
    status = 'not_evaluated' if spread > .3 else ('pass' if ratio >= 2 and peak <= LIMIT_GIB else 'fail')
    return dict(status=status, speedup=ratio, peak_gib=peak, relative_range=spread, rates=rates)


def run(manifest, out):
    out.mkdir(parents=True)
    tuning = {width: [] for width in WIDTHS}
    for n in range(3):
        for width in WIDTHS:
            ref = out / 'tune-1-0' if width != 1 or n else None
            tuning[width].append(measure(manifest, out / f'tune-{width}-{n}', width, True, ref))
    width = max(WIDTHS[1:], key=lambda w: (statistics.median(r['steps_per_s'] for r in tuning[w]), -w))
    single, batch = [], []
    for n in range(5):
        ref = out / f'single-{n}'
        single.append(measure(manifest, ref, 1, False, out / 'single-0' if n else None))
        batch.append(measure(manifest, out / f'batch-{n}', width, False, ref))
    summary = assess(single, batch)
    report = dict(summary=summary, command=sys.argv, cpu_affinity=sorted(os.sched_getaffinity(0)),
                  tuning=tuning, selected=width, single=single, batch=batch)
    (out / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(summary))
    return 0 if summary['status'] == 'pass' else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--width', type=int, choices=WIDTHS, help=argparse.SUPPRESS)
    parser.add_argument('--tune', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.width:
        trial(args.manifest, args.out, args.width, args.tune)
        return 0
    return run(args.manifest, args.out)


if __name__ == '__main__':
    sys.exit(main())
