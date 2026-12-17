"""Score on a separate process after the measured operations have returned."""
import csv
import json
import math
import os
from pathlib import Path
import resource
from statistics import median
import sys

from ros_probe import loopback


def run(tag):
    if tag == 'overhead':
        from protocol import run
        samples = run(timed='overhead')
        times = [median(r['full_ns'] for r in samples if r['trace'] == mode)
                 for mode in (False, True)]
        Path('overhead.json').write_text(json.dumps(dict(times=times, ratio=times[1]/times[0],
                                                       samples=samples), indent=2))
        return
    sizes = json.loads(Path('../live/sample.json').read_text())
    timings = loopback(sizes['selection_bytes'], sizes['response_bytes'], 10)
    env = dict(cpu_khz=Path('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq').read_text().strip(),
               temp=Path('/sys/class/thermal/thermal_zone0/temp').read_text().strip(),
               load=os.getloadavg(), rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    samples = [{} for _ in timings]
    if tag.startswith('C') or tag == 'warmC':
        from protocol import run
        samples = run(timed=True)
    for r, elapsed in zip(samples, timings):
        r.update(default_ns=elapsed, tag=tag)
    Path(tag+'.json').write_text(json.dumps(dict(env=env, samples=samples), indent=2))


def score():
    data = {k: [] for k in ('T', 'P', 'C', 'select', 'confirm')}
    with Path('timing.csv').open('w') as stream:
        out = csv.writer(stream)
        out.writerow(['tag', 'sample', 'default_ns', 'select_ns', 'confirm_ns'])
        for n in range(1, 6):
            for group in ('T', 'P', 'C'):
                tag = group + str(n)
                rows = json.loads(Path(tag+'.json').read_text())['samples']
                assert len(rows) == 10
                for i, row in enumerate(rows):
                    data[group].append(row['default_ns'])
                    if group == 'C':
                        for name in ('select', 'confirm'):
                            data[name].append(row[name+'_ns'])
                    out.writerow([tag, i, row['default_ns'], row.get('select_ns'), row.get('confirm_ns')])
    metrics = {k: sorted(v)[math.ceil(.95*len(v))-1] for k, v in data.items()}
    for k in ('P', 'T'):
        metrics['C/'+k] = metrics['C']/metrics[k]
    metrics['memory.peak'] = 'not_evaluated'
    Path('metrics.json').write_text(json.dumps(metrics, indent=2))
    with Path('cases.jsonl').open('a') as stream:
        for k, limit in [('C/P', 1.10), ('C/T', 1.10), ('select', 100_000_000), ('confirm', 100_000_000)]:
            print(json.dumps(dict(case=k, expected_max=limit, actual=metrics[k])), file=stream)


if __name__ == '__main__':
    if sys.argv[1] == 'score':
        score()
    else:
        run(sys.argv[1])
