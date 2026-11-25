"""Compile behavioral controls against installed O headers/libraries."""
import hashlib,json,subprocess
from pathlib import Path
root=Path(__file__).resolve().parent
work=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
prefix=work/'install-production/uld_occ_observer'
rows=[]
for name in ('snapshot_clock','verified_empty','observation_evidence'):
 source=work/'src/uld_occ_observer/test'/('test_'+name+'.cpp');executable=root/('native_'+name)
 command=['c++','-std=c++17','-I'+str(prefix/'include'),'-I/opt/ros/humble/include',str(source),str(prefix/'lib/libuld_occ_observer_io.a'),str(prefix/'lib/libuld_occ_observer_core.a'),'-L/opt/ros/humble/lib','-loctomap','-loctomath','-lyaml-cpp','-lcrypto','-lpthread','-o',str(executable)]
 with (root/('native_'+name+'_compile.log')).open('x') as log:subprocess.run(command,check=True,stdout=log,stderr=subprocess.STDOUT,timeout=60)
 with (root/('native_'+name+'.log')).open('x') as log:result=subprocess.run([str(executable)],stdout=log,stderr=subprocess.STDOUT,timeout=15)
 rows.append(dict(name=name,exit_code=result.returncode,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest()))
 if result.returncode:break
record=dict(passed=len(rows)==3 and all(r['exit_code']==0 for r in rows),controls=rows,libraries={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (prefix/'lib').glob('*.a')})
(root/'native_clock.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps({k:v for k,v in record.items() if k!='libraries'}));raise SystemExit(0 if record['passed'] else 1)
