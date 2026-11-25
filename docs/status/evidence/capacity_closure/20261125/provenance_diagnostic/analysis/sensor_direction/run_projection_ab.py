"""Isolate interpolation from camera projection and point-cloud angle fixes."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
OUTPUT=ROOT/'projection_ab01'
RENDERER=Path('/home/adamliao/.cache/elfin-rendering-projection-20261126/install')
OUTPUT.mkdir(exist_ok=False)
cases=('plane','raised','old_plane','old_raised','aligned_raised')
plan=dict(scored_units=0,worlds=10,frames_per_world=3,capture_s=90,cleanup_s=40,
    invariant='same world, publisher, optical projection and compiled libraries; only interpolation toggled',
    controls=dict(fallback_xyz_difference_max_m=0.0,no_return_masks_equal=True,
                  interior_absolute_range_error_max_m=.001,plane_ROI_error_max_m=.00002,
                  range_error_increase_max_m=.00002,minimum_nonplanar_finite_samples=1),
    no_adoption='old calibration-comparison failure retained; this diagnostic does not waive it or change product gates',
    mode='nearest control uses a positive tanHalfFov uniform branch to retain the same shader interface; labelled candidate only changes intensity')
(OUTPUT/'plan.json').write_text(json.dumps(plan,indent=2))
for mode in ('nearest','interpolated'):
    resource=OUTPUT/(mode+'_resources')
    shutil.copytree(RENDERER/'share/ignition/ignition-rendering6',resource)
    shader,=resource.rglob('gpu_rays_2nd_pass_fs.glsl')
    text=shader.read_text()
    if mode=='nearest':
        text=text.replace('vec4 nearest = texture2D(source, uv);',
            'vec4 nearest = texture2D(source, uv);\n  if (tanHalfFov.x > 0.0 && tanHalfFov.y > 0.0) return nearest;')
    else:
        text=text.replace('vec4 nearest = texture2D(source, uv);',
            'vec4 nearest = texture2D(source, uv);\n  nearest.g = -1.0;')
        text=text.replace('nearest.r=corrected;','nearest.r=corrected;\n  nearest.g=1.0;')
    shader.write_text(text)
    for case in cases:
        label=mode+'_'+case
        command=json.loads((ROOT/'projection_control01'/(case+'_command.json')).read_text())
        command[2]='IGN_RENDERING_RESOURCE_PATH='+str(resource.resolve())
        command[command.index('--out')+1]=str(OUTPUT/label)
        files=[Path(__file__),ROOT/'run_native_sequence.py',OUTPUT/'plan.json',shader,
               Path(command[command.index('--world')+1])]
        hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
        (OUTPUT/(label+'_freeze.json')).write_text(json.dumps(hashes,indent=2))
        (OUTPUT/(label+'_command.json')).write_text(json.dumps(command,indent=2))
        with (OUTPUT/(label+'.log')).open('x') as log:
            result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=145)
        ogre=(Path.home()/'.ignition/rendering/ogre.log').read_text()
        (OUTPUT/(label+'_ogre.log')).write_text(ogre)
        assert str(resource.resolve()/'ogre/media/materials/programs') in ogre
        print(label,result.returncode,flush=True)
        assert result.returncode==0
        assert hashes=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in hashes}
