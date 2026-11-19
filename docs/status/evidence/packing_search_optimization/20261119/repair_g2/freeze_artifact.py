"""Archive actual working bytes and installed artifacts before scored evaluation."""
import hashlib,json,subprocess,tarfile
from pathlib import Path
root=Path.cwd().resolve()
evidence=root/'docs/status/evidence/packing_search_optimization/20261119'
folder=evidence/'repair_g2/freeze'
folder.mkdir(exist_ok=False)
build=json.loads((evidence/'repair_g2/build_final/manifest.json').read_text())
assert build['passed'] and not build['concurrent_changes']
assert json.loads((evidence/'repair_g2/build_final/install_check.json').read_text())['passed']
assert json.loads((evidence/'repair_g2/offline_final/identity_summary.json').read_text())['complete']
source=set(build['source_after'])
source.update(json.loads((evidence/'initial_identity.json').read_text())['files'])
tracked=subprocess.check_output(['git','ls-files','-z','--cached','--others','--exclude-standard','--','src','scripts','deployment_ws/src']).decode().split('\0')
source.update(p for p in tracked if p)
source={p for p in source if (root/p).is_file() and '__pycache__' not in p and not p.endswith('.pyc')}
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files={str(root/p):digest(root/p) for p in sorted(source)}
for p in sorted((root/'install-production').rglob('*')):
    if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc':files[str(p)]=digest(p)
contract=json.loads((evidence/'repair_g2/evaluation_pending/evaluator_contract.draft.json').read_text())
for name in contract['packing_search']['baseline_profiles'].values():
    p=Path(name);files[str(p)]=digest(p)
    catalog=p.parent/'catalog.yaml'
    if catalog.is_file():files[str(catalog)]=digest(catalog)
for p in (evidence/'repair_g2/build_final/manifest.json',evidence/'repair_g2/build_final/install_check.json',
          evidence/'repair_g2/offline_final/identity_summary.json',Path('/home/adamliao/.cache/elfin-semantic/20261112-operation-g1/DEPLOYED.json')):
    files[str(p)]=digest(p)
identity=dict(revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
    build_revision=build['revision'],source_files=len(source),frozen_files=len(files),files=files,
    symlinks={name:str(Path(name).readlink()) for name in files if Path(name).is_symlink()})
(folder/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
(folder/'dirty.patch').write_bytes(subprocess.check_output(['git','diff','--binary','HEAD']))
(folder/'status.z').write_bytes(subprocess.check_output(['git','status','--porcelain=v1','-z']))
with tarfile.open(folder/'source.tar.gz','w:gz') as archive:
    for p in sorted(source):archive.add(root/p,arcname=p,recursive=False)
(folder/'artifacts.json').write_text(json.dumps({p.name:digest(p) for p in folder.iterdir() if p.is_file()},indent=2)+'\n')
print(json.dumps({k:v for k,v in identity.items() if k not in ('files','symlinks')}))
