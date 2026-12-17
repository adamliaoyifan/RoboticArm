"""Summarize five independent scene rounds and paired common-path runs."""
import json
from pathlib import Path
import sys

import numpy as np

out = Path(sys.argv[1])
metrics = {'p95': 1.10, 'total': 1.10, 'rss': 1.15}
values = {key: [] for key in metrics}
passed = True
for i in range(1, 6):
    row = {k: json.loads((out/str(i)/f'{k}.json').read_text()) for k in 'ABPC'}
    assert row['C']['digest'] == row['P']['digest']
    for key in metrics:
        values[key].append(row['C'][key]/row['P'][key])
    for case in 'AB':
        run = row[case]
        print(i, case, run['seconds'], run['size'])
        passed &= run['seconds'] <= 12 and run['size'] <= 8*1024**2
for key, ratios in values.items():
    median = np.median(ratios)
    mad = np.median(abs(np.asarray(ratios)-median))
    print(key, ratios, 'median', median, 'MAD', mad)
    passed &= median <= metrics[key] and abs(metrics[key]-median) >= mad
if not passed:
    raise SystemExit('performance gate not met')
