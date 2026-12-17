"""Five paired measurements. Nearest-rank p95 of five is their maximum."""
import csv
import json
from pathlib import Path
import sys


def score(root):
    samples = {}
    for file in sorted(root.glob('*/*/timing.json')):
        run, case = file.parent.parent.name, file.parent.name
        samples[run, case] = json.loads(file.read_text())
    with (root / 'timing.csv').open('w') as f:
        out = csv.writer(f)
        out.writerow(['run', 'case', 'stage', 's', 'peak_rss_kib'])
        for (run, case), row in samples.items():
            for stage, seconds in row['seconds'].items():
                out.writerow([run, case, stage, seconds, row['peak_rss_kib']])
    scores = {}
    for case in 'AB':
        def series(prefix):
            return [samples[prefix+str(n), case] for n in range(1, 6)]

        for plane in ('P1', 'P3'):
            lists = [(root / ('study'+str(n)) / case / (plane+'.json')).read_bytes() for n in range(1, 6)]
            assert len(set(lists)) == 1
        metrics = {p: max(row['seconds'][p] for row in series('study')) for p in ('P1', 'P3')}
        for stage in ('P', 'C'):
            metrics[stage+'_p95_s'] = max(row['seconds']['native'] for row in series(stage))
            metrics[stage+'_rss_kib'] = max(row['peak_rss_kib'] for row in series(stage))
        metrics['time_ratio'] = metrics['C_p95_s'] / metrics['P_p95_s']
        metrics['rss_ratio'] = metrics['C_rss_kib'] / metrics['P_rss_kib']
        scores[case] = metrics
    (root / 'metrics.json').write_text(json.dumps(scores, indent=2))
    for metrics in scores.values():
        assert max(metrics['P1'], metrics['P3']) <= 10
        assert metrics['time_ratio'] <= 1.10 and metrics['rss_ratio'] <= 1.15


if __name__ == '__main__':
    score(Path(sys.argv[1]))
