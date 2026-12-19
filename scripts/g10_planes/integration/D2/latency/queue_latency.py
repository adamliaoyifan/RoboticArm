"""Pair the same v4 workload across two persistent, independently sourced trees."""
from contextlib import contextmanager
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
from statistics import median
import subprocess
import sys
import traceback
from xml.etree import ElementTree as ET


CAP_NS = dict(receipt_ns=100_000_000, dequeue_to_submit_ns=3_000_000_000, recapture_ns=20_000_000_000)
OUTCOMES = ('VERIFIED', 'FAILED')
SIDES = ('T', 'D2')
BATCH = 10


def environment():
    return dict(utc=datetime.now(timezone.utc).isoformat(), load=os.getloadavg(),
                cpu_mC=int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()),
                affinity=sorted(os.sched_getaffinity(0)),
                power=Path('/var/lib/nvpmodel/status').read_text().strip())


@contextmanager
def worker(side, out):
    folder = out / side
    folder.mkdir()
    command = ['bash', '-ec', 'source scripts/setup/env.sh >&2; exec /usr/bin/python3 -B "$@"',
               'worker', str(Path(__file__).with_name('sample.py')), str(folder), str(BATCH)]
    with (folder/'worker.log').open('w') as log, subprocess.Popen(
            command, cwd=os.environ[side], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            text=True, stderr=log) as process:
        try:
            if process.stdout.readline().strip() != 'ready':
                raise RuntimeError(f'{side} setup failed, see {log.name}')
            yield process
        finally:
            process.stdout.close()
            process.stdin.close()
            status = process.wait()
            (folder/'exit').write_text(f'{status}\n')
            if status == 3:
                raise AssertionError(f'{side} queue contract failed, see {log.name}')
        if status:
            raise RuntimeError(f'{side} worker exited {status}')


def collect(out):
    rows = []
    with worker('T', out) as ref, worker('D2', out) as candidate, (out/'cases.jsonl').open('w') as cases:
        workers = dict(T=ref, D2=candidate)
        inputs = [json.loads((out / side / 'inputs.json').read_bytes())['sha256'] for side in SIDES]
        if inputs[0] != inputs[1]:
            raise RuntimeError('Map or scene inputs do not match')
        for number in range(6):
            order = SIDES if number == 0 or number % 2 else SIDES[::-1]
            for outcome in OUTCOMES:
                for side in order:
                    process = workers[side]
                    env = environment()
                    print(number, outcome, file=process.stdin, flush=True)
                    for index in range(BATCH):
                        line = process.stdout.readline()
                        if not line:
                            raise RuntimeError(f'{side} incomplete at {outcome}-{number}-{index}')
                        r = json.loads(line)
                        assert r['input']['request_id'] == f'{outcome}-{number}-{index}'
                        assert r['start'] <= r['dequeue'] <= r['recaptured'] <= r['submitted'] <= r['finished']
                        row = dict(side=side, round=number, outcome=outcome, index=index,
                                   target=r['input']['placement_id'], frames=r['frames'], domain=r['domain'],
                                   reason=r['result']['diagnostic'], segments=len(r['result']['path']),
                                   receipt_ns=r['receipt']-r['start'],
                                   dequeue_to_submit_ns=r['submitted']-r['dequeue'],
                                   recapture_ns=r['recaptured']-r['dequeue'])
                        rows.append(row)
                        print(json.dumps(dict(row, environment=env)), file=cases, flush=True)
    return rows


def score(rows):
    expected = {(s, n, o, i) for s in SIDES for n in range(6) for o in OUTCOMES for i in range(BATCH)}
    records = {(r['side'], r['round'], r['outcome'], r['index']): r for r in rows}
    if records.keys() != expected or len(rows) != len(expected):
        return 'not_evaluated', ['Incomplete or duplicate samples']
    for s, n, o, i in expected:
        a, b = records['T', n, o, i], records[s, n, o, i]
        if any(a[k] != b[k] for k in ('target', 'frames', 'domain', 'reason', 'segments')):
            return 'not_evaluated', [f'Workload mismatch at {o}-{n}-{i}']
        if any(b.get(k, 0) <= 0 for k in CAP_NS):
            return 'not_evaluated', [f'Missing timing at {s}/{o}-{n}-{i}']

    metrics = []
    for outcome in OUTCOMES:
        for metric, cap in CAP_NS.items():
            stats = {}
            for side in SIDES:
                groups = [[records[side, n, outcome, i][metric] for i in range(BATCH)] for n in range(1, 6)]
                values = sum(groups, [])
                rounds = list(map(median, groups))
                stats[side] = dict(count=len(values), min=min(values), max=max(values),
                                   round_medians=rounds, median=median(rounds),
                                   over_cap=sum(v > cap for v in values))
            ratio = stats['D2']['median'] / stats['T']['median']
            passed = ratio <= 1.10 and not any(s['over_cap'] for s in stats.values())
            metrics.append(dict(outcome=outcome, metric=metric, cap=cap, ratio=ratio, passed=passed, **stats))
    return ('pass' if all(m['passed'] for m in metrics) else 'fail'), metrics


def main(out):
    trees = {}
    for name in SIDES:
        root = os.environ[name]
        revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True)
        dirty = subprocess.check_output(['git', 'status', '--porcelain'], cwd=root, text=True)
        trees[name] = dict(root=root, revision=revision.strip(), dirty=len(dirty.splitlines()))
    manifest = dict(start=environment(), trees=trees, python=sys.version, host=platform.uname(),
                    workload='v4 Unix bridge, archived O/P3, synthetic 8x8 RGB-D and counting solver',
                    live_robot='not_evaluated', warmups=1, rounds=5, requests_per_outcome=BATCH,
                    aggregation='median of five round medians, absolute cap on every scored request')
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2))
    status, details = 'not_evaluated', []
    try:
        rows = collect(out)
        with (out/'timing.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        status, details = score(rows)
    except Exception as error:
        details = [repr(error)]
        if isinstance(error, AssertionError):
            status = 'fail'
        traceback.print_exc()
    finally:
        errors = (sum(not detail['passed'] for detail in details)
                  if details and isinstance(details[0], dict) else 1)
        report = dict(status=status, errors=errors, end=environment(), metrics=details)
        (out/'result.json').write_text(json.dumps(report, indent=2))
        (out/'RESULT.md').write_text(f"# Offline queue latency\n\n{status}\n\n{manifest['workload']}. "
                                     "See result.json for round medians and individual maxima.\n")
        suite = ET.Element('testsuite', name='offline-queue', tests='1', failures=str(int(status != 'pass')))
        case = ET.SubElement(suite, 'testcase', name='v4 paired latency')
        if status != 'pass':
            ET.SubElement(case, 'failure', message=status).text = json.dumps(details)
        ET.ElementTree(suite).write(out/'tests.xml')
    return {'pass': 0, 'fail': 1, 'not_evaluated': 2}[status]


if __name__ == '__main__':
    sys.exit(main(Path(os.environ['OUT'])))
