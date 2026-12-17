"""Score only matched work. Never count missing motion evidence as a pass."""
from pathlib import Path
from statistics import median
import json
import sys


def score(folder):
    rows = [json.loads(line) for line in (folder/'times.jsonl').read_text().splitlines()]
    cases = {}
    for case in ('P3-A', 'P3-B', 'P1-A', 'P1-B'):
        by_side = {side: [r for r in rows if r['case']==case and r['side']==side]
                   for side in ('T', 'P', 'C')}
        assert all([r['run'] for r in samples]==list(range(6)) for samples in by_side.values())
        assert len({(r['mask'], r['counts']['WDH'] if 'WDH' in r['counts'] else 0,
                     r['counts']['DWH']) for r in rows if r['case']==case}) == 1
        metrics = {s: [r['upright_ns']/1e6 for r in samples[1:]] for s,samples in by_side.items()}
        ratio = median(metrics['C']) / median(metrics['P'])
        total = [r['total_ns']/1e6 for r in by_side['C'][1:]]
        assert all(r['counts'] == by_side['C'][0]['counts'] for r in by_side['C'])
        cases[case] = dict(counts=by_side['C'][0]['counts'], upright_ms=metrics, ratio=ratio,
                           full_ms=total, passed=ratio<=1.1 and max(total)<=10000)
    result = dict(cases=cases, catalog_passed=all(row['passed'] for row in cases.values()),
                  verified_manual_motion='not_evaluated', trajectory_render='not_evaluated',
                  reason='No matching frozen suction observation, capture and start joints for A/B',
                  merge=False)
    (folder/'status.json').write_text(json.dumps(result, indent=2))
    return result


if __name__ == '__main__':
    sys.exit(0 if score(Path(sys.argv[1]))['catalog_passed'] else 1)
