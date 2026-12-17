"""Aggregate alternating G6 and study builds. Measurement boundaries are per case."""
import csv
import json
from pathlib import Path
import statistics
import sys


def summarize(values):
    return dict(min=min(values), median=statistics.median(values), max=max(values),
                p95=sorted(values)[(len(values)*95-1)//100])


def score(root):
    cases = {}
    with (root/'timing.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(('case', 'round', 'version', 'cold_s', 'refresh_ms', 'worker_rss_kib'))
        for case in 'AB':
            timings = {'P': [], 'C': [], 'refresh_ms': []}
            for run in range(1, 6):
                for side in ('P', 'C'):
                    path = root/f'{side}{run}'/case
                    report = json.loads((path/'scene.json').read_text())
                    if side == 'P':
                        baseline = report
                    else:
                        assert report['inputs'] == baseline['inputs']
                        assert all(report['scene'][k] == v for k, v in baseline['scene'].items())
                        events = json.loads((path/'events.json').read_text())
                        assert len(events) == 2 and not events[0]['hit'] and events[1]['hit']
                        assert events[-1]['builds'] == 1 and not events[-1]['rebuilds']
                        timings['refresh_ms'].append(report['refresh_ms'])
                    assert report['size'] == 5697369
                    timings[side].append(report['seconds'])
                    writer.writerow((case, run, side, report['seconds'], report.get('refresh_ms'),
                                     report['rss_kib']))
            cases[case] = {k: summarize(values) for k, values in timings.items()}

    defaults = {}
    for side in ('P', 'C'):
        runs = [json.loads((root/f'{side}{i}-small.json').read_text()) for i in range(1, 6)]
        assert len({r['digest'] for r in runs}) == 1
        assert all(len(r['times']) == 30 for r in runs)
        defaults[side] = dict(times=summarize([t for r in runs for t in r['times']]),
                              digest=runs[0]['digest'], rss_kib=max(r['rss'] for r in runs))
    assert defaults['C']['digest'] == defaults['P']['digest']
    ratio = defaults['C']['times']['p95']/defaults['P']['times']['p95']
    rss = defaults['C']['rss_kib']/defaults['P']['rss_kib']
    result = dict(archive=cases, default=defaults, default_p95_ratio=ratio, worker_rss_ratio=rss)
    (root/'metrics.json').write_text(json.dumps(result, indent=2))
    for row in cases.values():
        assert row['C']['p95'] <= 12 and row['refresh_ms']['p95'] <= 250, row
    assert ratio <= 1.10 and rss <= 1.15, (ratio, rss)


if __name__ == '__main__':
    score(Path(sys.argv[1]))
