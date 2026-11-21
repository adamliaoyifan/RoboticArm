#!/usr/bin/env python3
"""Save exact new-attempt argv, streams, exit, wall time and child RSS."""
import argparse, datetime, hashlib, json, resource, subprocess, time
from pathlib import Path

p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--timeout',type=float,default=1800);p.add_argument('argv',nargs=argparse.REMAINDER);a=p.parse_args()
root=Path(__file__).resolve().parent;out=root/'commands'/a.name
out.mkdir(parents=True,exist_ok=False)
argv=a.argv[1:] if a.argv[:1]==['--'] else a.argv
started=datetime.datetime.now(datetime.timezone.utc).isoformat();t=time.monotonic()
with (out/'stdout.log').open('wb') as stdout,(out/'stderr.log').open('wb') as stderr:
 try:
  process=subprocess.run(argv,stdout=stdout,stderr=stderr,timeout=a.timeout,check=False);code=process.returncode;error=None
 except subprocess.TimeoutExpired:
  code=124;error='COMMAND_TIMEOUT'
row=dict(name=a.name,argv=argv,cwd=str(Path.cwd()),started_at=started,elapsed_s=time.monotonic()-t,exit=code,error=error,child_maxrss_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss)
row['streams']={str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [out/'stdout.log',out/'stderr.log']}
(out/'result.json').write_text(json.dumps(row,indent=2)+'\n')
with (root/'commands.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
print(json.dumps(row));raise SystemExit(code)
