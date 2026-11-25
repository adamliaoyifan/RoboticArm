import hashlib,json,subprocess
from pathlib import Path
r=Path(__file__).resolve().parent
work=Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126')
m=json.loads((r.parent/'evaluation/first_box_diagnostic/manifest.json').read_text())
libs=m['metrics_capture_health']['loaded_control_libraries']
plugin=next(Path(p) for p in libs if 'rendering6-ogre' in p)
core=next(Path(p) for p in libs if p.endswith('libignition-rendering6.so.6.6.4'))
script=r.parents[1]/'g3_failure_review/run_frozen_rendering_control_g4.py'
plan=json.loads((r/'native_plane/plan.json').read_text())
for p,digest in plan['worlds'].items():assert hashlib.sha256(Path(p).read_bytes()).hexdigest()==digest
for name in ('plane','raised'):
 command=[str(work/'scripts/production/run.sh'),'/usr/bin/python3',str(script),
  '--world',str(r/'native_plane'/(name+'.sdf')),'--out',str(r/'native_plane'/name),
  '--stop-script',str(work/'scripts/stop_sim.sh'),'--plugin-path',str(plugin.parent),
  '--library-path',str(core.parent),'--expected-renderer-sha',libs[str(plugin)]]
 (r/'native_plane'/(name+'_command.json')).write_text(json.dumps(command,indent=2))
 with (r/'native_plane'/(name+'.log')).open('x') as log:
  result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
 print(name,result.returncode,flush=True)
 if result.returncode:raise SystemExit(result.returncode)
