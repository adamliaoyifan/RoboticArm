"""Engineering input snapshot/check; never claims independent review authority."""
import argparse,hashlib,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('record',type=Path);p.add_argument('--create',action='store_true');a=p.parse_args();root=a.record.resolve().parent

def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()

if a.create:
 assert not a.record.exists()
 c=json.loads((root/'commands03.json').read_text());w=Path(c['cwd']);build=json.loads((root/'build03/manifest.json').read_text());assert build['passed'] is True
 paths={w/s for s in build['source_after']}
 for base in [w/'install-production',w/'scripts/production']:
  paths.update(f for f in base.rglob('*') if f.is_file() and not {'__pycache__','.pytest_cache'}&set(f.parts) and f.suffix not in ['.pyc','.pyo'])
 paths.update([root/'commands03.json',root/'REPAIR_DECISION03.md',root/'assets03.json',root/'build03/manifest.json',Path(__file__).resolve(),root/'run_command03.py'])
 for command in c['commands'].values():
  paths.update(Path(s) for s in command if Path(s).is_file())
  for flag in ['--profile-config','--pickup-recovery-config','--entry-survey-config']:
   if flag in command:paths.add(Path(command[command.index(flag)+1]))
 v=dict(workspace=str(w),revision=c['product_revision'],authority='user engineering, not independent acceptance',files={str(f):sha(f) for f in sorted(paths)})
 a.record.write_text(json.dumps(v,indent=2)+'\n')
v=json.loads(a.record.read_text());w=Path(v['workspace']);assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=w,text=True).strip()==v['revision'];assert not subprocess.check_output(['git','status','--porcelain'],cwd=w,text=True).strip()
errors=[f for f,h in v['files'].items() if not Path(f).is_file() or sha(f)!=h];assert not errors,errors[:10]
print(json.dumps(dict(passed=True,files=len(v['files']),record_sha256=sha(a.record))))
