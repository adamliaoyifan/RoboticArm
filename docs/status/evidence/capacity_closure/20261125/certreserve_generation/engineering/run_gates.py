import json,subprocess,time
from pathlib import Path
r=Path(__file__).resolve().parent
w=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
run=str(w/'scripts/production/run.sh')
rows=[]
jobs=[('install',[run,'python3',str(w/'scripts/production/check_install.py'),'--output',str(r/'install.json')]),('native_safety',[run,'python3',str(r/'native_checks.py')]),('native_map',[run,'python3',str(r/'native_map02.py')]),('native_core',[run,'python3',str(r/'native_clock.py')]),('cli',['python3',str(r.parent/'contract/qualify_dispatch.py'),'--output',str(r/'cli_controls')]),('sensor',['python3',str(r/'run_native.py')]),('sensor_qualify',['python3',str(r/'qualify_native.py')])]
for name,command in jobs:
 start=time.monotonic()
 with (r/(name+'_driver.log')).open('x') as log:
  result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=750)
 rows.append(dict(name=name,argv=command,exit_code=result.returncode,elapsed_s=time.monotonic()-start))
 (r/'gates_progress.json').write_text(json.dumps(rows,indent=2)+'\n')
 print(name,result.returncode,flush=True)
 if result.returncode:raise SystemExit(result.returncode)
