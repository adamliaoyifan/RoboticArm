"""Test perspective reciprocal-W depth instead of interpolated XYZ norm."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'reciprocal_depth01';OUT.mkdir()
resources=OUT/'resources'
shutil.copytree(ROOT/'projection_ab01/interpolated_resources',resources)
shader,=resources.rglob('gpu_rays_1st_pass_fs.glsl')
material,=resources.rglob('gpu_rays.material')
text=shader.read_text()
assert 'float l = length(point.xyz);' in text
text=text.replace('varying vec4 point;', 'uniform vec4 viewportSize;')
text=text.replace('float l = length(point.xyz);', '''// Perspective fragment W is reciprocal camera depth. Reconstruct the
  // texel-center camera ray from its actual projection and viewport.
  vec2 screen = 2.0 * gl_FragCoord.xy / viewportSize.xy - 1.0;
  vec3 ray = vec3(screen.x / gl_ProjectionMatrix[0][0],
                  screen.y / gl_ProjectionMatrix[1][1], 1.0);
  float l = length(ray) / gl_FragCoord.w;''')
shader.write_text(text)
text=material.read_text()
assert text.count('param_named_auto near near_clip_distance')==1
material.write_text(text.replace('param_named_auto near near_clip_distance',
    'param_named_auto viewportSize viewport_size\n    param_named_auto near near_clip_distance'))
plan=dict(scored_units=0,worlds=2,frames_per_world=3,capture_s=90,cleanup_s=40,
    source='raster_trace01: all nine first-pass texels already carry residual at each of four regression rays',
    intervention='first-pass reciprocal camera depth from gl_FragCoord.w and actual projection/viewport',
    invariants='same renderer binary, projection, indexed publisher, second-pass V2 stencil; no floor or per-ray condition',
    gates=dict(plane_ROI_max_m=.00002,full_interpolated_normal_max_m=.00002,
               range_error_increase_max_m=.00002,no_new_finite_or_missing=True),
    next='No adoption from two planes; passing planes require real obstacle, boundary, one-row and installed-owner controls')
(OUT/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
for case in ('plane','old_plane'):
    command=json.loads((ROOT/'projection_control01'/(case+'_command.json')).read_text())
    command[2]='IGN_RENDERING_RESOURCE_PATH='+str(resources)
    command[command.index('--out')+1]=str(OUT/case)
    paths=[Path(__file__),ROOT/'run_native_sequence.py',OUT/'plan.json',shader,material,
        Path(command[command.index('--world')+1])]
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    (OUT/(case+'_freeze.json')).write_text(json.dumps(hashes,indent=2)+'\n')
    (OUT/(case+'_command.json')).write_text(json.dumps(command,indent=2)+'\n')
    with (OUT/(case+'.log')).open('x') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
    ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUT/(case+'_ogre.log')).write_text(ogre)
    assert str(resources/'ogre/media/materials/programs') in ogre
    print(case,result.returncode,flush=True)
    assert result.returncode==0
    assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
