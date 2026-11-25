"""Two non-scored diagnostic worlds; intensity labels shader branch only."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parent
WORK = Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126')
RENDERER = Path('/home/adamliao/.cache/elfin-rendering-plane-v2-20261126/install')
OUTPUT = ROOT / 'shader_trace01'
OUTPUT.mkdir(exist_ok=False)
resources = OUTPUT / 'resources'
shutil.copytree(RENDERER / 'share/ignition/ignition-rendering6', resources)
shader, = resources.rglob('gpu_rays_2nd_pass_fs.glsl')
text = shader.read_text().replace('vec4 nearest = texture2D(source, uv);',
    'vec4 nearest = texture2D(source, uv);\n  nearest.g = -1.0;')
text = text.replace('nearest.r=corrected;', 'nearest.r=corrected;\n  nearest.g=1.0;')
shader.write_text(text)
plan = dict(scored_units=0, intent='identify branch, range unchanged versus indexed v2',
    attempts=2, capture_s_per_world=90, cleanup_s_per_world=40,
    branches={'nearest': -1, 'planar': 1},
    requirements=['identical finite masks and XYZ <= 20um against matching previous combined capture',
                  'actual library and shader-resource binding', 'zero residuals'],
    product_adoption=False)
(OUTPUT / 'plan.json').write_text(json.dumps(plan, indent=2))
for label in ('plane', 'old_plane'):
    previous = ROOT / 'native01' / ('combined_' + label)
    command = json.loads((ROOT / 'native01' / ('combined_' + label + '_command.json')).read_text())
    command[2] = 'IGN_RENDERING_RESOURCE_PATH=' + str(resources.resolve())
    command[command.index('--out')+1] = str(OUTPUT / label)
    world = Path(command[command.index('--world')+1])
    files = [world, shader, Path(__file__), OUTPUT / 'plan.json']
    frozen = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    (OUTPUT / (label+'_freeze.json')).write_text(json.dumps(frozen,indent=2))
    (OUTPUT / (label+'_command.json')).write_text(json.dumps(command,indent=2))
    with (OUTPUT / (label+'.log')).open('x') as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=145)
    ogre = (Path.home()/'.ignition/rendering/ogre.log').read_text()
    (OUTPUT / (label+'_ogre.log')).write_text(ogre)
    assert str(resources.resolve()/'ogre/media/materials/programs') in ogre
    print(label,result.returncode,flush=True)
    assert result.returncode == 0
    assert frozen == {p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in frozen}
