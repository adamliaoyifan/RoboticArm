"""Isolated first-pass camera depth control, not an installed product edit."""
import hashlib
import json
from pathlib import Path
import shutil

ROOT=Path(__file__).resolve().parent
SOURCE=Path('/home/adamliao/.cache/elfin-rendering-plane-v2-20261126/install/share/ignition/ignition-rendering6')
OUTPUT=ROOT/'direct_depth01'
OUTPUT.mkdir(exist_ok=False)
shutil.copytree(SOURCE,OUTPUT/'resources')
first,=(OUTPUT/'resources').rglob('gpu_rays_1st_pass_fs.glsl')
second,=(OUTPUT/'resources').rglob('gpu_rays_2nd_pass_fs.glsl')
first.write_text(first.read_text().replace('vec4(l, retro, 0, 1.0)',
    'vec4(l, retro, -point.z, 1.0)'))
text=second.read_text().replace('  // One-sided neighborhoods',
    '  if (texSize.x < 3.0 || texSize.y < 3.0) return nearest;\n  // One-sided neighborhoods')
text=text.replace('      float range=texture2D(source,sampleUV).r;',
    '      vec4 sample=texture2D(source,sampleUV);\n      float range=sample.r;')
text=text.replace('      inverseDepth[y*3+x]=1.0/(range*cameraRay(sampleUV).z);',
    '      if (!(sample.b > 0.0)) return nearest;\n      inverseDepth[y*3+x]=1.0/sample.b;')
second.write_text(text)
plan=dict(scored_units=0,attempts=2,frames_per_world=3,capture_s=90,cleanup_s=40,
    hypothesis='first-pass camera depth avoids reconstructing depth from rounded range and approximate texel direction',
    workload=['current plane','old plane'],
    unchanged=['range, intensity and no-return in first pass','3x3 planarity tolerance',
               'requested ray angles','map and product'],
    gates={'ROI_height_error_m':.00002,'direction_rad':2e-7,'all_frames_preserved':True},
    adoption='requires remaining obstacle/discontinuity/shape controls; not authorized by this experiment')
(OUTPUT/'plan.json').write_text(json.dumps(plan,indent=2))
(OUTPUT/'shader_identity.json').write_text(json.dumps({str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (first,second)},indent=2))
