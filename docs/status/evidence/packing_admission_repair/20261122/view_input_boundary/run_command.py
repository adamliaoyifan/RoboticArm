#!/usr/bin/env python3
"""Save exact new-attempt argv, streams, exit, wall time and child RSS."""
import argparse, datetime, hashlib, json, os, resource, signal, subprocess, time
from pathlib import Path

p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--timeout',type=float,default=1800);p.add_argument('argv',nargs=argparse.REMAINDER);a=p.parse_args()
root=Path(__file__).resolve().parent;out=root/'commands'/a.name
out.mkdir(parents=True,exist_ok=False)
argv=a.argv[1:] if a.argv[:1]==['--'] else a.argv
objects=root/'program_objects';objects.mkdir(exist_ok=True)
inputs=[]
for path in [Path(__file__),*root.glob('*.py'),*(Path(value) for value in argv)]:
 if not path.is_file() or path.stat().st_size>8*1024*1024:continue
 raw=path.read_bytes();sha=hashlib.sha256(raw).hexdigest();target=objects/(sha+'-'+path.name)
 if not target.exists():target.write_bytes(raw)
 inputs.append(dict(path=str(path),sha256=sha,object=str(target.relative_to(root))))
(out/'program_inputs.json').write_text(json.dumps(inputs,indent=2)+'\n')
started=datetime.datetime.now(datetime.timezone.utc).isoformat();t=time.monotonic()
with (out/'stdout.log').open('wb') as stdout,(out/'stderr.log').open('wb') as stderr:
 try:
  process=subprocess.Popen(argv,stdout=stdout,stderr=stderr,start_new_session=True)
  code=process.wait(timeout=a.timeout);error=None
 except subprocess.TimeoutExpired:
  try:os.killpg(process.pid,signal.SIGKILL)
  except ProcessLookupError:pass
  process.wait()
  code=124;error='COMMAND_TIMEOUT'
row=dict(name=a.name,argv=argv,cwd=str(Path.cwd()),started_at=started,elapsed_s=time.monotonic()-t,exit=code,error=error,child_maxrss_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss)
row['streams']={str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [out/'stdout.log',out/'stderr.log']}
(out/'result.json').write_text(json.dumps(row,indent=2)+'\n')
with (root/'commands.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
print(json.dumps(row));raise SystemExit(code)
