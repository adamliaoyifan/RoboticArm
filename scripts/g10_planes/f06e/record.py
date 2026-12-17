"""Summarize browser receipts. A missing hardware gate cannot count as a pass."""
import csv
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

phase, folder, code = sys.argv[1:]
out = Path(folder)
status = 'fail' if int(code) else 'pass'
overlay = os.getenv('F06E_OVERLAY')
manifest = dict(phase=phase, revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
                python=sys.version, host=platform.platform(), load=os.getloadavg(), overlay=overlay,
                command=sys.argv, clock='performance.now / monotonic_ns', dirty=False,
                capture_complete=not int(code), replay_possible=bool(list(out.rglob('*.npz'))),
                rgb='not_evaluated', memory_peak='not_evaluated')
(out/'manifest.json').write_text(json.dumps(manifest, indent=2))
with (out/'timing.csv').open('w') as stream:
    writer = csv.writer(stream)
    writer.writerow(['input', 'sample', 'ms', 'bytes'])
    for path in sorted(out.rglob('events.jsonl')):
        for line in path.read_text().splitlines():
            row = json.loads(line)
            if 'ms' in row:
                writer.writerow([path.parent.name, row['label'], row['ms'], row['bytes']])
with (out/'cases.jsonl').open('w') as stream:
    print(json.dumps(dict(phase=phase, functional=status)), file=stream)
(out/'RESULT.md').write_text(f'# F06E {phase}\n\nBrowser and test assertions {status}.\n'
    'No hardware or ROS graph. Archive lacks RGB. Memory peak, full performance qualification '
    'and operator review are not_evaluated. See events.jsonl and timing.csv.\n')
