import hashlib,json,subprocess
from pathlib import Path
r=Path(__file__).resolve().parent;a=r.parent
work=Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126')
original=work/'install-production/ignition_rendering_vendor/opt/ignition-rendering6'
candidate=Path('/home/adamliao/.cache/elfin-rendering-plane-v2-20261126/install')
old=a.parents[1]/'g3_failure_review/native_g7'
cases=[('rebuilt_original','original',original,a/'native_plane/plane.sdf'),
 ('indexed_original','indexed',original,a/'native_plane/plane.sdf'),
 ('combined_plane','indexed',candidate,a/'native_plane/plane.sdf'),
 ('combined_raised','indexed',candidate,a/'native_plane/raised.sdf'),
 ('combined_old_plane','indexed',candidate,old/'patched_plane/world.sdf'),
 ('combined_old_raised','indexed',candidate,old/'patched_raised/world.sdf')]
output=r/'native01';output.mkdir(exist_ok=False)
for name,label,renderer,world in cases:
 lib=renderer/'lib';sensor=r/label/'libignition-sensors6-gpu_lidar.so.6.9.0'
 plugin=lib/'libignition-rendering6-ogre.so.6.6.4';core=lib/'libignition-rendering6.so.6.6.4'
 links=output/(name+'_libraries');links.mkdir()
 for file,alias in [(sensor,'libignition-sensors6-gpu_lidar.so.6'),(core,'libignition-rendering6.so.6'),(plugin,'libignition-rendering6-ogre.so.6')]:
  (links/alias).symlink_to(file.resolve())
 shaders=list(renderer.rglob('gpu_rays_2nd_pass_fs.glsl'));assert len(shaders)==1
 files=[sensor,plugin,core,world,*shaders,r/'run_native_control.py',Path(__file__),r/'PLAN.md']
 frozen={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
 (output/(name+'_freeze.json')).write_text(json.dumps(frozen,indent=2))
 command=[str(work/'scripts/production/run.sh'),'/usr/bin/env',
 'IGN_RENDERING_RESOURCE_PATH='+str(renderer/'share/ignition/ignition-rendering6'),'/usr/bin/python3',str(r/'run_native_control.py'),
 '--world',str(world),'--out',str(output/name),'--stop-script',str(work/'scripts/stop_sim.sh'),
 '--plugin-path',str(lib),'--library-path',str(links),'--expected-renderer-sha',frozen[str(plugin)],'--expected-sensor-sha',frozen[str(sensor)]]
 (output/(name+'_command.json')).write_text(json.dumps(command,indent=2))
 with (output/(name+'.log')).open('x') as log:result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
 ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text();(output/(name+'_ogre.log')).write_text(ogre)
 assert str(renderer/'share/ignition/ignition-rendering6/ogre/media/materials/programs') in ogre
 print(name,result.returncode,flush=True)
 if result.returncode:raise SystemExit(result.returncode)
 assert frozen=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in frozen}
(output/'post_identity.json').write_text(json.dumps(dict(passed=True,cases=len(cases))))
