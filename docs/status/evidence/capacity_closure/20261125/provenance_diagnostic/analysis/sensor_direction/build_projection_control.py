"""Build a one-line canvas-visibility intervention from the frozen renderer."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
SOURCE=Path('/home/adamliao/.cache/elfin-rendering-plane-v2-20261126/source')
CACHE=Path('/home/adamliao/.cache/elfin-rendering-projection-20261126')
CACHE.mkdir(exist_ok=False)
shutil.copytree(SOURCE,CACHE/'source')
source=CACHE/'source/ogre/src/OgreGpuRays.cc'
text=source.read_text()
old='  this->dataPtr->visual->SetMaterial(canvasMaterial);\n\n  this->dataPtr->visual->SetVisible(true);'
new='  this->dataPtr->visual->SetMaterial(canvasMaterial);\n\n  // Internal stitching canvas must not enter the first physical scene pass.\n  // Render() enables it only for the second pass, then hides it again.\n  this->dataPtr->visual->SetVisible(false);'
assert text.count(old)==1
text=text.replace(old,new)
old_projection='this->dataPtr->ogreCamera->setAutoAspectRatio(true);'
assert text.count(old_projection)==1
text=text.replace(old_projection, '''// Keep the configured optical projection: integer texture dimensions
  // are a rasterization detail, not a new camera aspect ratio.
  this->dataPtr->ogreCamera->setAutoAspectRatio(false);''')
source.write_text(text)
(CACHE/'build').mkdir()
out=ROOT/'projection_control01';out.mkdir(exist_ok=False)
(out/'plan.json').write_text(json.dumps(dict(scored_units=0,
    hypothesis='auto aspect ratio overrides optical projection with rounded raster ratio',
    configured_aspect=0.6766132011453434, raster_aspect=2048/3027,
    intervention='disable first camera auto aspect, retain configured projection; qualified hidden startup canvas',
    controls='four prior worlds plus separately frozen aligned raised positive; three frames each; indexed publisher',
    gates=dict(ROI_height_m=.00002, direction_rad=2e-7, obstacle_interior_m=.001,
               maximum_range_error_increase_m=.00002),
    oracle='finite SDF plane within range; out-of-domain finite returns separately retained, not given invented infinite-plane range',
    boundary='raw no-return differences and all failed gates retained; no product adoption from ROI alone',
    capture_s=90,cleanup_s=40,attempts=5),indent=2))
commands=[['cmake',str(CACHE/'source'),'-DCMAKE_INSTALL_PREFIX='+str(CACHE/'install'),
    '-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF','-DSKIP_ogre2=ON','-DSKIP_optix=ON',
    '-DCMAKE_DISABLE_FIND_PACKAGE_IgnOGRE2=ON'],
    ['cmake','--build','.', '--target','ignition-rendering6-ogre','--parallel','4'],
    ['cmake','--install','.']]
(out/'build_commands.json').write_text(json.dumps(commands,indent=2))
for i,command in enumerate(commands):
    with (out/f'build{i:02}.log').open('x') as log:
        result=subprocess.run(command,cwd=CACHE/'build',stdout=log,stderr=subprocess.STDOUT)
    print(i,result.returncode,flush=True)
    assert result.returncode==0
(out/'source_sha256.json').write_text(json.dumps({str(source):hashlib.sha256(source.read_bytes()).hexdigest()},indent=2))
