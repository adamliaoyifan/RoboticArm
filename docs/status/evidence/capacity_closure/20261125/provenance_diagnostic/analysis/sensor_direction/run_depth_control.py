"""Run two native planes with directly preserved camera depth."""
import hashlib
import json
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parent
OUTPUT=ROOT/'direct_depth01'
for label in ('plane','old_plane'):
    command=json.loads((ROOT/'native01'/('combined_'+label+'_command.json')).read_text())
    command[2]='IGN_RENDERING_RESOURCE_PATH='+str((OUTPUT/'resources').resolve())
    command[4]=str(ROOT/'run_native_sequence.py')
    command[command.index('--out')+1]=str(OUTPUT/label)
    files=[Path(command[4]),Path(command[command.index('--world')+1]),Path(__file__),OUTPUT/'plan.json']
    files+=list((OUTPUT/'resources').rglob('gpu_rays*glsl'))
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (OUTPUT/(label+'_freeze.json')).write_text(json.dumps(hashes,indent=2))
    (OUTPUT/(label+'_command.json')).write_text(json.dumps(command,indent=2))
    with (OUTPUT/(label+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUTPUT/(label+'_ogre.log')).write_text(ogre)
    assert str((OUTPUT/'resources/ogre/media/materials/programs').resolve()) in ogre
    print(label,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
