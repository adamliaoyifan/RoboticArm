import subprocess,json
from pathlib import Path
r=Path(__file__).resolve().parent
w=Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126')
rows=[]
for name in ('native_map02','native_clock'):
 argv=[str(w/'scripts/production/run.sh'),'/usr/bin/python3',str(r/(name+'.py'))]
 with (r/(name+'.log')).open('x') as log: result=subprocess.run(argv,stdout=log,stderr=subprocess.STDOUT,timeout=180)
 rows.append(dict(argv=argv,exit_code=result.returncode))
 (r/'remaining_checks.json').write_text(json.dumps(rows,indent=2))
 if result.returncode:raise SystemExit(result.returncode)
