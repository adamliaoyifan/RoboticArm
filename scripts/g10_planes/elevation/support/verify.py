"""Replay the installed S2 boundary. Save truth separately from each request."""

import argparse
from dataclasses import asdict
from datetime import datetime
from hashlib import sha256
import json
import os
from pathlib import Path
from statistics import median
import subprocess
import sys
import time
import traceback

from g10_planes.elevation.support.cases import prepare
from g10_planes.elevation.support.reference import CASES, compare, reference
from luggage_packing import held_reactions, held_support


S0_DIGEST = 'c8cbdc3cc713b12ebde93aff08e38313f25e5680fbd6bbb724bfea1d01903dbd'
PARENT = 'f87f5e3b7a8dbc88be65a2a1ee2b9f7f9fd34ac1'
D2 = 'b4a42dbe75a7e29680fb491e777adfec6e32866b'
LIMIT_MS = 250.


def command(*args):
    return subprocess.check_output(args, text=True).strip()


def save(path, obj):
    with path.open('x') as handle:
        json.dump(obj, handle, allow_nan=False, default=asdict)
        handle.flush()
        os.fsync(handle.fileno())


def hardware():
    paths = [*Path('/sys/class/thermal').glob('thermal_zone*/temp'),
             *Path('/sys/devices/system/cpu/cpufreq').glob('policy*/scaling_cur_freq')]
    # Some Orin thermal zones advertise read permission but return no bytes.
    readings = {}
    for path in paths:
        try:
            raw = path.read_bytes()
        except OSError:
            raw = None
        readings[str(path)] = raw.decode().strip() if raw else None
    return readings


def freeze(source):
    if command('git', 'status', '--porcelain'):
        raise RuntimeError('dirty_tree')
    revision = command('git', 'rev-parse', 'HEAD')
    if sha256(source.read_bytes()).hexdigest() != S0_DIGEST:
        raise RuntimeError('wrong_S0')
    for module in (held_support, held_reactions):
        installed = Path(module.__file__).resolve()
        local = Path('src/luggage_packing/luggage_packing') / installed.name
        if (not installed.is_relative_to(Path('install').resolve()) or
                installed.read_bytes() != local.read_bytes()):
            raise RuntimeError('mixed_install')
        for rev in (PARENT, D2):
            if command('git', 'ls-tree', rev, '--', str(local)):
                raise RuntimeError('recheck_comparability')
    return revision


def run(args):
    out = args.output
    revision = freeze(args.inputs)
    out.mkdir()
    save(out/'manifest.json', dict(
        started_at=datetime.now().astimezone().isoformat(), mode=args.mode,
        revision=revision, dirty_count=0, S0_sha256=S0_DIGEST, inputs=str(args.inputs),
        installed=held_support.__file__, python=sys.version, command=sys.argv,
        platform=command('uname', '-a'), power=command('/usr/sbin/nvpmodel', '-q'),
        device=Path('/proc/device-tree/model').read_text().strip('\x00'),
        environment={v: os.environ.get(v) for v in ('AMENT_PREFIX_PATH', 'RMW_IMPLEMENTATION',
                     'ROS_LOCALHOST_ONLY', 'ROS_DISTRO', 'OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS')},
        D2=D2, parent=PARENT, comparison='incomparable: neither baseline has S2',
        scope='controlled carryon, 100 cells, two bounded views, fixed target, no actuator',
        clock='monotonic_ns', initial_resources=hardware()))
    requests = {}
    expected = {name: reference(name) for name in CASES}
    save(out/'truth.json', expected)
    for name in CASES:
        frames, request = prepare(name)
        save(out/(name+'.frames.json'), frames)
        save(out/(name+'.request.json'), request)
        requests[name] = request

    times = {name: [] for name in CASES}
    order = [list(CASES)]
    if args.mode == 'score':
        order += [list(CASES)[::(-1 if i % 2 else 1)] for i in range(5)]
    calls = 0
    with (out/'trace.jsonl').open('x') as trace:
        for index, names in enumerate(order):
            for name in names:
                request_id = f'{index}-{name}'
                record = dict(request_id=request_id, case=name, iteration=index,
                              stage='evaluate_support', source=requests[name]['snapshot'].source_digest)
                started = time.monotonic_ns()
                try:
                    result = held_support.evaluate_support(**requests[name])
                    ended = time.monotonic_ns()
                    record.update(start_ns=started, end_ns=ended, ms=(ended-started)/1e6,
                                  observed=result)
                    discrepancy = compare(expected[name], result)
                    if record['ms'] > LIMIT_MS:
                        discrepancy = 'timeout'
                except Exception:
                    record.update(start_ns=started, error=traceback.format_exc())
                    discrepancy = 'exception'
                record['failure'] = discrepancy
                trace.write(json.dumps(record, allow_nan=False)+'\n')
                trace.flush()
                os.fsync(trace.fileno())
                calls += 1
                if discrepancy:
                    save(out/'failure.json', dict(
                        revision=revision, dirty_count=0, request_id=request_id, stage='evaluate_support',
                        failure=discrepancy, upstream=name+'.frames.json', request=name+'.request.json',
                        output='trace.jsonl', downstream='truth.json', resources=hardware(),
                        replay_possible=True, capture_complete=True, missing=[],
                        window='all available observations for this independent static request'))
                    raise RuntimeError((request_id, discrepancy))
                if index:
                    times[name].append(record['ms'])
    if freeze(args.inputs) != revision:
        raise RuntimeError('revision_changed')
    timings = {name: dict(n=len(row), min_ms=min(row), median_ms=median(row), max_ms=max(row))
               for name, row in times.items() if row}
    report = dict(revision=revision, dirty_count=0, verdict='pass', cases=len(CASES),
                  calls=calls, limit_ms=LIMIT_MS, timings=timings, field='not_evaluated',
                  measured_load_cases=0, boundary='controlled S2 only', external_actions=0,
                  teardown='in-process only, no services or simulation started',
                  resources=hardware(), completed_at=datetime.now().astimezone().isoformat())
    save(out/'summary.json', report)
    print(args.mode, revision, len(CASES), 'controls,', calls, 'calls')
    if timings:
        print('max ms', max(row['max_ms'] for row in timings.values()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('rehearse', 'score'))
    parser.add_argument('inputs', type=Path)
    parser.add_argument('output', type=Path)
    run(parser.parse_args())
