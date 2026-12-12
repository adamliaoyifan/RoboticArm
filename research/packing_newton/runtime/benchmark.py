"""Compare equal nominal-volume work. Policy decisions are checked separately."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from hashlib import sha256
import json
import multiprocessing
import os
from pathlib import Path
import resource
from statistics import median
import subprocess
import sys
from time import perf_counter

import numpy as np


CPU_PROCESSES = (1, 4, 8, 16, 32)
GPU_BATCHES = (1, 8, 32, 64, 128)
REPEATS = 16
CANDIDATES = 8
SCORED_GROUPS = 1280


def _expand_tuning(array):
    if len(array) != 40:
        raise ValueError('EXPECTED_40_TUNING_GROUPS')
    # Match production group count and scheduling without using scored rows.
    return np.concatenate([array] * (SCORED_GROUPS // len(array)))


def _open_inputs(root, tune):
    archive = root / ('tune.npz' if tune else 'geometry.npz')
    reference = root / ('tune_expected.npy' if tune else 'expected.npy')
    with np.load(archive, allow_pickle=False) as arrays:
        data = tuple(np.ascontiguousarray(arrays[k]) for k in ('states', 'active', 'bounds'))
    expected = np.load(reference, allow_pickle=False)
    n = 40 if tune else SCORED_GROUPS
    for array, dtype, shape in (
        (data[0], np.uint8, (n, 50, 40, 40)), (data[1], np.uint8, (n, 50, 40, 40)),
        (data[2], np.int32, (n, CANDIDATES, 6)), (expected, np.int32, (n, CANDIDATES)),
    ):
        if array.dtype != dtype or array.shape != shape:
            raise ValueError(f'workload mismatch {array.dtype} {array.shape}')
    if tune:
        data = tuple(_expand_tuning(array) for array in data)
        expected = _expand_tuning(expected)
    for array in (*data, expected):
        array.flags.writeable = False
    return data, expected


def _init_worker(data):
    global _inputs
    _inputs = data


def _cpu_range(interval):
    from .policy.geometry import cpu
    start, stop = interval
    return cpu(*(a[start:stop] for a in _inputs))


def intervals(n, width):
    return [(i, min(i + width, n)) for i in range(0, n, width)]


@contextmanager
def _runner(kind, parallelism, data):
    n = len(data[0])
    if kind == 'cpu':
        work = intervals(n, min(128, (n + parallelism - 1) // parallelism))
        if parallelism == 1:
            _init_worker(data)
            yield lambda: np.concatenate(list(map(_cpu_range, work)))
        else:
            # Fork only in CPU-only subprocesses before any CUDA initialization.
            with ProcessPoolExecutor(max_workers=parallelism, mp_context=multiprocessing.get_context('fork'),
                                     initializer=_init_worker, initargs=(data,)) as pool:
                yield lambda: np.concatenate(list(pool.map(_cpu_range, work)))
    else:
        from .policy.geometry import Device
        batches = tuple(np.arange(a, b, dtype=np.int32) for a, b in intervals(n, parallelism))
        device = Device(*data, device='cuda:0')
        yield lambda: np.concatenate([device.evaluate(indices) for indices in batches])


def _check(verdicts, expected, path):
    if verdicts.dtype != expected.dtype or not np.array_equal(verdicts, expected):
        np.savez_compressed(path / 'divergence.npz', actual=verdicts, expected=expected)
        raise ValueError('GPU_OR_CPU_DECISION_MISMATCH')


def trial(root, out, *, kind, parallelism, tune):
    from .policy.contract import read_manifest
    start = perf_counter()
    read_manifest(root / 'input.json')
    data, expected = _open_inputs(root, tune)
    loaded = perf_counter()
    with _runner(kind, parallelism, data) as run:
        _check(run(), expected, out)
        warmed = perf_counter()
        durations = []
        checks = []
        for _ in range(REPEATS):
            begin = perf_counter()
            actual = run()
            ready = perf_counter()
            _check(actual, expected, out)
            durations.append(ready - begin)
            checks.append(perf_counter() - ready)
        writing = perf_counter()
        np.save(out / 'actual.npy', actual, allow_pickle=False)
        saved = perf_counter()
    elapsed = saved - start
    total = int(expected.size * len(durations))
    width = parallelism if kind == 'gpu' else min(128, (len(expected)+parallelism-1)//parallelism)
    report = dict(kind=kind, parallelism=parallelism, tune=tune, candidates=total,
                  groups_per_call=[b-a for a, b in intervals(len(expected), width)],
                  input_sha256=sha256((root / 'input.json').read_bytes()).hexdigest(),
                  read_s=loaded-start, initialize_and_warm_s=warmed-loaded,
                  query_s=durations, check_s=checks, write_s=saved-writing,
                  candidates_per_s=total/elapsed, warm_query_per_s=total/sum(durations),
                  incl_checks_per_s=total/(sum(durations)+sum(checks)), elapsed_s=elapsed,
                  peak_self_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  largest_child_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,
                  result_sha256=sha256(actual.tobytes()).hexdigest())
    if kind == 'gpu':
        import warp as wp
        report['pool_peak_bytes'] = wp.get_mempool_used_mem_high(wp.get_device('cuda:0'))
    (out / 'run.json').write_text(json.dumps(report, indent=2) + '\n')


def _instrumented_run(root, out, kind, width, tune):
    out.mkdir()
    command = [sys.executable, '-I', '-m', 'packing_newton.benchmark',
               '--input', str(root), '--out', str(out), '--trial', kind, '--width', str(width)]
    if tune:
        command.append('--tune')
    env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    with (out / 'process.log').open('x') as log, (out / 'load.jsonl').open('x') as samples:
        started = perf_counter()
        with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env) as process:
            while process.poll() is None:
                cores = [line for line in Path('/proc/stat').read_text().splitlines() if line.startswith('cpu')]
                gpu = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,temperature.gpu',
                                      '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=10)
                print(json.dumps(dict(elapsed_s=perf_counter()-started, cpu_jiffies=cores,
                                      gpu_util_mib_c=gpu.stdout.strip())), file=samples, flush=True)
                try:
                    process.wait(timeout=1.)
                except subprocess.TimeoutExpired:
                    pass
        if process.returncode:
            raise RuntimeError(f'failed trial, inspect {out}')
    result = json.loads((out / 'run.json').read_text())
    result['process_s'] = perf_counter() - started
    return result


def fastest(results):
    return max(results, key=lambda width: (median(results[width]), -width))


def verdict(cpu, gpu):
    if len(cpu) != 5 or len(gpu) != 5:
        return dict(cpu=cpu, gpu=gpu, status='not_evaluated')
    speedup = median(gpu) / median(cpu)
    noise = max((max(rates)-min(rates))/median(rates) for rates in (cpu, gpu))
    status = 'not_evaluated' if noise > .30 else (
        'pass' if speedup >= 1.5 else 'fail')
    return dict(cpu=cpu, gpu=gpu, speedup=speedup, relative_range=noise, status=status)


def compare(root, out):
    out.mkdir(parents=True)
    runs = []
    selected = {}
    rates = {'cpu': [], 'gpu': []}
    warm = {'cpu': [], 'gpu': []}
    for kind, widths in (('cpu', CPU_PROCESSES), ('gpu', GPU_BATCHES)):
        tunings = {width: [] for width in widths}
        for i in range(3):
            for width in widths:
                sample = _instrumented_run(root, out / f'tune-{kind}-{width}-{i}', kind, width, True)
                tunings[width].append(sample['candidates_per_s'])
                runs.append(sample)
        selected[kind] = fastest(tunings)
    for i in range(5):
        for kind in ('cpu', 'gpu'):
            width = selected[kind]
            sample = _instrumented_run(root, out / f'score-{kind}-{i}', kind, width, False)
            rates[kind].append(sample['candidates_per_s'])
            warm[kind].append(sample['warm_query_per_s'])
            runs.append(sample)
    summary = verdict(**rates)
    if (len({row['result_sha256'] for row in runs if not row['tune']}) != 1
            or len({row['input_sha256'] for row in runs}) != 1):
        raise ValueError('SCORED_INPUTS_CHANGED')
    metadata = dict(summary=summary, warm_queries=verdict(**warm), selected=selected,
                    trials=runs, host=os.uname(), command=sys.argv,
                    cpu_affinity=sorted(os.sched_getaffinity(0)))
    (out / 'summary.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(json.dumps(dict(selected=selected, **summary)))
    return 0 if summary['status'] == 'pass' else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--trial', choices=('cpu', 'gpu'), help=argparse.SUPPRESS)
    parser.add_argument('--width', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--tune', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.trial:
        trial(args.input, args.out, kind=args.trial, parallelism=args.width, tune=args.tune)
        return 0
    return compare(args.input, args.out)


if __name__ == '__main__':
    sys.exit(main())
