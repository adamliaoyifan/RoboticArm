import json,subprocess
from pathlib import Path
r=Path(__file__).resolve().parent
w=Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126')
(r/'checks').mkdir(exist_ok=True)
rows=[]
for name in ('run_installed_checks','native_checks','native_map','native_clock'):
 command=[str(w/'scripts/production/run.sh'),'/usr/bin/python3',str(r/(name+'.py'))]
 with (r/(name+'.log')).open('x') as log:
  result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=180)
 rows.append(dict(name=name,exit_code=result.returncode,argv=command))
 (r/'check_sequence.json').write_text(json.dumps(rows,indent=2))
 if result.returncode:raise SystemExit(result.returncode)
