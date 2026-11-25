import json,subprocess
from pathlib import Path
root=Path(__file__).resolve().parent
run='/home/adamliao/.cache/elfin-capacity-clock-20261126/scripts/production/run.sh'
rows=[]
for name in ['native_checks','native_ik_checks','native_view','native_map','native_attachment','native_capture','native_clock']:
 command=[run,'/usr/bin/python3',str(root/(name+'.py'))]
 with (root/(name+'.log')).open('x') as log:
  result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=180)
 rows.append(dict(name=name,argv=command,exit_code=result.returncode))
 (root/'native_sequence.json').write_text(json.dumps(rows,indent=2))
 if result.returncode:raise SystemExit(result.returncode)
