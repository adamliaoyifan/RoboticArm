"""Time the unmodified full replay launcher in isolated shells."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

out = Path(sys.argv[1])
roots = {'P': Path(os.environ['G6_PARENT_ROOT']), 'C': Path.cwd()}
metrics = ['wall_s', 'update_p95_ms', 'extract_ms', 'rss_kib']
results = {}
with (out/'timings.csv').open('x') as file:
    writer = csv.writer(file)
    writer.writerow(['trial', 'version', *metrics, 'empty', 'tf_rejected', 'queued', 'load'])
    for trial in ['cold', 'warm', 1, 2, 3, 4, 5, 'profile']:
        for version in ('C' if trial == 'profile' else 'CP' if trial in (2, 4) else 'PC'):
            name = f'{trial}-{version}'
            dest = out/name
            cmd = ['taskset', '-c', '2,3', 'bash', 'deployment_ws/scripts/plane_replay.sh',
                   '--verify', '--out', str(dest)]
            if Path('/usr/bin/time').exists():
                cmd = ['/usr/bin/time', '-v', '-o', str(out/(name+'.time')), *cmd]
            with (out/(name+'.log')).open('x') as log:
                start = time.monotonic()
                process = subprocess.Popen(cmd, cwd=roots[version], stdout=log,
                                           stderr=subprocess.STDOUT,
                                           env={'HOME': str(Path.home()), 'PATH': '/usr/bin:/bin'})
                _, status, usage = os.wait4(process.pid, 0)
                process.returncode = os.waitstatus_to_exitcode(status)
                wall = time.monotonic()-start
                if status:
                    raise RuntimeError(name)
            result = json.loads((dest/'result.json').read_text())
            counts = json.loads((dest/'input.json').read_text())
            assert (result['frames'], result['used'], result['patches']) == (708, 867625, 7)
            values = [wall, result['update_nonempty_ms']['p95'], result['extract_ms'], usage.ru_maxrss]
            writer.writerow([trial, version, *values, 708-result['nonempty'],
                             counts['frames']-708, counts['matched']['QUEUE_FULL'], os.getloadavg()])
            file.flush()
            results[trial, version] = np.array(values)
            if (trial, 'C') in results and (trial, 'P') in results:
                for subset in ('maps', 'integrated', 'even', 'odd', 'first_half', 'second_half'):
                    with np.load(out/f'{trial}-C/{subset}.npz') as c, np.load(out/f'{trial}-P/{subset}.npz') as p:
                        for key in p.files:
                            np.testing.assert_array_equal(c[key], p[key])
ratios = np.stack([results[i,'C']/results[i,'P'] for i in range(1, 6)])
report = {}
for key, values, limit in zip(metrics, ratios.T, (1.1, 1.1, 1.1, 1.15)):
    median = np.median(values)
    mad = np.median(abs(values-median))
    verdict = 'not_evaluated' if abs(median-limit) < mad else 'failed' if median > limit else 'passed'
    report[key] = dict(ratios=values.tolist(), median=median, mad=mad, low=min(values),
                       high=max(values), verdict=verdict)
manifest = json.loads((out/'profile-C/manifest.json').read_text())
report['controls_and_subsets_fraction'] = 1-manifest['through_overview_s']/manifest['duration_s']
(out/'metrics.json').write_text(json.dumps(report, indent=2))
sys.exit(int(any(report[key]['verdict'] != 'passed' for key in metrics)))
