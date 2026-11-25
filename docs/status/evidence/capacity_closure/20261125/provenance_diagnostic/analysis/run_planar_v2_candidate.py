"""Four prospective native worlds, isolated renderer, immutable product untouched."""
import hashlib,json,subprocess
from pathlib import Path
r=Path(__file__).resolve().parent
work=Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126')
cache=Path('/home/adamliao/.cache/elfin-rendering-plane-v2-20261126')
lib=cache/'install/lib';plugin=lib/'libignition-rendering6-ogre.so.6.6.4'
script=r.parents[1]/'g3_failure_review/run_frozen_rendering_control_g4.py'
old=r.parents[1]/'g3_failure_review/native_g7'
worlds={'plane':r/'native_plane/plane.sdf','raised':r/'native_plane/raised.sdf',
        'old_plane':old/'patched_plane/world.sdf','old_raised':old/'patched_raised/world.sdf'}
out=r/'planar_v2_candidate01';out.mkdir(exist_ok=False)
files=[*worlds.values(),script,Path(__file__),r/'PLANAR_V2_PLAN.md',r/'PLANAR_REPAIR_PLAN.md',
 cache/'source/ogre/src/OgreGpuRays.cc',*lib.glob('libignition-rendering6*.so.6.6.4')]
files+=list((cache/'install').rglob('gpu_rays_2nd_pass_fs.glsl'))
assert len([p for p in files if p.name=='gpu_rays_2nd_pass_fs.glsl'])==1
hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
(out/'freeze.json').write_text(json.dumps(hashes,indent=2))
for name,world in worlds.items():
 command=[str(work/'scripts/production/run.sh'),'/usr/bin/env',
  'IGN_RENDERING_RESOURCE_PATH='+str(cache/'install/share/ignition/ignition-rendering6'),'/usr/bin/python3',str(script),
  '--world',str(world),'--out',str(out/name),'--stop-script',str(work/'scripts/stop_sim.sh'),
  '--plugin-path',str(lib),'--library-path',str(lib),'--expected-renderer-sha',hashes[str(plugin)]]
 (out/(name+'_command.json')).write_text(json.dumps(command,indent=2))
 with (out/(name+'.log')).open('x') as log:
  result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
 (out/(name+'_ogre.log')).write_bytes((Path.home()/'.ignition/rendering/ogre.log').read_bytes())
 print(name,result.returncode,flush=True)
 if result.returncode:raise SystemExit(result.returncode)
assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
(out/'post_identity.json').write_text(json.dumps(dict(passed=True,files=len(hashes))))
