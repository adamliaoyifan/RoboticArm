"""Engineering input identity; never an independent review release."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
p=argparse.ArgumentParser();p.add_argument('--create',action='store_true');a=p.parse_args()
r=Path(__file__).resolve().parent;f=r/'freeze01.json';c=json.loads((r/'commands01.json').read_text());w=Path(c['cwd'])
def sha(path):
 h=hashlib.sha256()
 with path.open('rb') as stream:
  for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
 return h.hexdigest()
if a.create:
 if f.exists():raise FileExistsError(f)
 build=json.loads((r/'build02/manifest.json').read_text());assert build['passed'] and not build['concurrent_changes']
 paths={w/s for s in build['source_after']}
 for base in (w/'install-production',w/'scripts/production'):
  paths.update(p for p in base.rglob('*') if p.is_file() and p.suffix not in ('.pyc','.pyo')
               and not {'__pycache__','.pytest_cache'}&set(p.parts))
 for row in json.loads((r/'asset_receipt.json').read_text())['links']:
  link=Path(row['link']);assert link.resolve()==Path(row['target']).resolve()
  if link.is_file():paths.add(link)
  else:paths.update(link/name for name in row['files'])
 paths.update(r/name for name in ('commands01.json','input_profile.yaml','recovery.json','entry_survey.json',
                                  'asset_receipt.json','build02/manifest.json','freeze.py','run_case.py'))
 paths.add(Path('/home/adamliao/.cache/elfin-semantic/20261112-operation-g1/DEPLOYED.json'))
 for command in c['commands'].values():paths.update(Path(v) for v in command if Path(v).is_file())
 f.write_text(json.dumps(dict(revision=c['product_revision'],workspace=str(w),
       authority=c['authority'],files={str(p):sha(p) for p in sorted(paths)}),indent=2)+'\n')
d=json.loads(f.read_text())
assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=w,text=True).strip()==d['revision']
assert not subprocess.check_output(['git','status','--porcelain'],cwd=w,text=True).strip()
errors=[name for name,digest in d['files'].items() if not Path(name).is_file() or sha(Path(name))!=digest]
print(json.dumps(dict(passed=not errors,files=len(d['files']),errors=errors,freeze_sha256=sha(f))))
raise SystemExit(int(bool(errors)))
