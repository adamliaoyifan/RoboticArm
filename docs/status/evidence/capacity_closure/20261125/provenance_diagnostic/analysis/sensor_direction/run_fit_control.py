"""Two-plane diagnostic: nine-sample affine least squares, unchanged gates."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'fit_control01'
OUT.mkdir()
plan=dict(scored_units=0,worlds=2,frames=3,capture_s=90,cleanup_s=40,
    change='replace center+four-neighbor fit with least-squares affine fit of all nine texels; add size<3 fallback',
    invariants='same scene, renderer library, indexed publisher, projection; no product mutation',
    gates=dict(plane_ROI_max_m=.00002,full_plane_normal_max_m=.00002,
               range_error_increase_max_m=.00002,no_new_misses=True,fallback_exact=True),
    next='Only a passing plane control permits raised/shape controls; retain every failure')
(OUT/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
resources=OUT/'resources'
shutil.copytree(ROOT/'projection_ab01/interpolated_resources',resources)
shader,=resources.rglob('gpu_rays_2nd_pass_fs.glsl')
text=shader.read_text()
text=text.replace('nearest.g = -1.0;','nearest.g = -1.0;\n  if (texSize.x < 3.0 || texSize.y < 3.0) return nearest;')
old='''  float dx=0.5*(inverseDepth[5]-inverseDepth[3]);
  float dy=0.5*(inverseDepth[7]-inverseDepth[1]);'''
new='''  // Centered least squares of the nine samples; constant offsets cancel
  // before summation to reduce loss of precision in small depth gradients.
  float dx=((inverseDepth[2]-inverseDepth[0]) +
            (inverseDepth[5]-inverseDepth[3]) +
            (inverseDepth[8]-inverseDepth[6]))/6.0;
  float dy=((inverseDepth[6]-inverseDepth[0]) +
            (inverseDepth[7]-inverseDepth[1]) +
            (inverseDepth[8]-inverseDepth[2]))/6.0;
  float centerInverse=inverseDepth[4];
  float adjustment=0.0;
  for (int i=0; i<9; ++i) adjustment += inverseDepth[i]-centerInverse;
  centerInverse += adjustment/9.0;'''
assert old in text
text=text.replace(old,new).replace('inverseDepth[4]+dx','centerInverse+dx')
shader.write_text(text)
for case in ('plane','old_plane'):
    command=json.loads((ROOT/'projection_control01'/(case+'_command.json')).read_text())
    command[2]='IGN_RENDERING_RESOURCE_PATH='+str(resources.resolve())
    command[command.index('--out')+1]=str(OUT/case)
    paths=[Path(__file__),ROOT/'run_native_sequence.py',OUT/'plan.json',shader,
        Path(command[command.index('--world')+1])]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    (OUT/(case+'_freeze.json')).write_text(json.dumps(hashes,indent=2)+'\n')
    (OUT/(case+'_command.json')).write_text(json.dumps(command,indent=2)+'\n')
    with (OUT/(case+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUT/(case+'_ogre.log')).write_text(ogre)
    assert str(resources.resolve()/'ogre/media/materials/programs') in ogre
    print(case,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
