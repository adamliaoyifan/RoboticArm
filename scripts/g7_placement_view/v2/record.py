"""Record unedited timestamps and evaluation coverage, including incomplete runs."""
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time


def git(*args):
    return subprocess.check_output(['git', *args], text=True).strip()


out, phase = Path(sys.argv[1]), sys.argv[2]
rc, start = map(int,sys.argv[3:5])
memory = 'recorded' if (out/'memory.csv').exists() else 'not_evaluated'
with (out/'timing.csv').open('w') as stream:
    writer = csv.writer(stream)
    writer.writerow(['source','round','step','stamp','ms','next_frame_ms'])
    if (out/'timing.jsonl').exists():
        for line in (out/'timing.jsonl').read_text().splitlines():
            row = json.loads(line)
            writer.writerow([row[k] for k in ('source','round','step','stamp','ms','raf')])
    if (out/'events.jsonl').exists():
        for line in (out/'events.jsonl').read_text().splitlines():
            row = json.loads(line)
            if 'revision' in row:
                writer.writerow(['passive',row['label'],'',row['revision'],row['ms'],''])
live = phase in ('live','perf')
files = ('frames.jsonl','input.cdr.zst','published.jsonl','processes.jsonl','timing.jsonl',
         'side_effects.csv') if live else ('log',)
missing = [f for f in files if not (out/f).exists()]
manifest = dict(phase=phase, revision=git('rev-parse','HEAD'),
    parent=git('-C',os.environ['PROOT'],'rev-parse','HEAD'),
    base=git('-C',os.environ['VIEW_BASE'],'rev-parse','HEAD'),
    dirty_count=len(git('status','--porcelain').splitlines()),
    plan_sha256=sha256((Path(os.environ['Q'])/'PLAN.sha256').read_bytes()).hexdigest(),
    host=platform.platform(), python=sys.version, domain=os.environ.get('ROS_DOMAIN_ID'),
    start_unix_s=start, end_unix_s=time.time(), seed=7, load=os.getloadavg(),
    clocks=['monotonic_ns','performance.now','header.stamp'],
    input='R1948, Replay A, F', memory_peak=memory, exit=rc, missing=missing,
    capture_complete=not missing and rc==0, replay_possible=live and not missing,
    bytes=sum(path.stat().st_size for path in out.rglob('*') if path.is_file()))
(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
(out/'cases.jsonl').write_text(json.dumps(dict(phase=phase,exit=rc,missing=missing))+'\n')
(out/'RESULT.md').write_text(f'{phase} exit {rc}\nmemory.peak {memory}\n'
                             'Field and operator review not_evaluated\n')
