"""Record one predeclared engineering command; no automatic replay or retry."""
import argparse,datetime,json,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('commands',type=Path);p.add_argument('kind');a=p.parse_args();c=json.loads(a.commands.read_text());out=a.commands.parent/(a.kind+'03.execution.json');assert not out.exists()
r=dict(argv=c['commands'][a.kind],cwd=c['cwd'],started_at=datetime.datetime.now().astimezone().isoformat());out.write_text(json.dumps(r,indent=2)+'\n');t=time.monotonic()
with out.with_suffix('.stdout.log').open('x') as stdout,out.with_suffix('.stderr.log').open('x') as stderr:
 s=subprocess.run(r['argv'],cwd=r['cwd'],stdout=stdout,stderr=stderr)
r.update(exit_code=s.returncode,elapsed_s=time.monotonic()-t,finished_at=datetime.datetime.now().astimezone().isoformat());out.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(dict(exit_code=s.returncode,elapsed_s=r['elapsed_s'])))
