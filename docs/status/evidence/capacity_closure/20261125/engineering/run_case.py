"""One recorded engineering invocation, bounded with owned SIGINT cleanup."""
import argparse
import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
p=argparse.ArgumentParser();p.add_argument('case',choices=['rehearsal','coverage1']);a=p.parse_args()
r=Path(__file__).resolve().parent;c=json.loads((r/'commands01.json').read_text());out=r/(a.case+'_execution.json')
if out.exists():raise FileExistsError(out)
subprocess.run(['python3',str(r/'freeze.py')],check=True)
active=[]
for path in Path('/proc').glob('[0-9]*/cmdline'):
 try:parts=path.read_bytes().decode().split('\0')
 except (OSError,UnicodeError):continue
 if ('launch' in parts and 'luggage_gazebo' in parts) or (len(parts)>1 and Path(parts[0]).name in ('ign','gz') and parts[1] in ('gazebo','sim')):
  active.append((path.parts[2],parts[:6]))
if active:raise RuntimeError('SIM_SLOT_BUSY:'+str(active))
mem={k:int(v.split()[0])*1024 for k,v in (line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())}
disk=shutil.disk_usage(r).free
assert disk>=c['limits']['minimum_free_disk_bytes'] and mem['MemAvailable']>=c['limits']['minimum_available_memory_bytes']
if a.case=='coverage1':
 s=json.loads((r/'rehearsal/summary.json').read_text());assert s['outcome']=='STARTUP_READY'
record=dict(argv=c['commands'][a.case],cwd=c['cwd'],authority=c['authority'],
 started_at=datetime.datetime.now().astimezone().isoformat(),disk_free_bytes=disk,mem_available_bytes=mem['MemAvailable'])
out.write_text(json.dumps(record,indent=2)+'\n');began=time.monotonic()
with (r/(a.case+'.stdout.log')).open('x') as stdout,(r/(a.case+'.stderr.log')).open('x') as stderr:
 child=subprocess.Popen(record['argv'],cwd=record['cwd'],stdout=stdout,stderr=stderr)
 last_disk_check=began;disk_bytes=0
 sent=None;limit=1050 if a.case=='rehearsal' else c['limits']['case_wall_s'];reason=None
 while child.poll() is None:
  if time.monotonic()-last_disk_check>=30:
   disk_bytes=sum(p.stat().st_size for p in (r/a.case).rglob('*') if p.is_file())
   last_disk_check=time.monotonic()
   if sent is None and disk_bytes>c['limits']['case_disk_bytes']:
    reason='ENGINEERING_DISK_LIMIT';child.send_signal(signal.SIGINT);sent=time.monotonic()
  if sent is None and time.monotonic()-began>limit:
   reason='ENGINEERING_OUTER_DEADLINE';child.send_signal(signal.SIGINT);sent=time.monotonic()
  if sent is not None and time.monotonic()-sent>180:
   reason='OWNED_CLEANUP_UNRESOLVED';break
  time.sleep(1)
 record.update(exit_code=child.poll(),last_measured_case_bytes=disk_bytes,elapsed_s=time.monotonic()-began,stop_reason=reason,
               finished_at=datetime.datetime.now().astimezone().isoformat())
out.write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record))
raise SystemExit(record['exit_code'] if record['exit_code'] is not None else 2)
