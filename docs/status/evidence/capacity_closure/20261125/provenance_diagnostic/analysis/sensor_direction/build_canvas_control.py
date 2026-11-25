"""Build a one-line canvas-visibility intervention from the frozen renderer."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
SOURCE=Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126/build-production/ignition_rendering_vendor/rendering-prefix/src/rendering')
CACHE=Path('/home/adamliao/.cache/elfin-rendering-canvas-20261126')
CACHE.mkdir(exist_ok=False)
shutil.copytree(SOURCE,CACHE/'source')
source=CACHE/'source/ogre/src/OgreGpuRays.cc'
text=source.read_text()
old='  this->dataPtr->visual->SetMaterial(canvasMaterial);\n\n  this->dataPtr->visual->SetVisible(true);'
new='  this->dataPtr->visual->SetMaterial(canvasMaterial);\n\n  // Internal stitching canvas must not enter the first physical scene pass.\n  // Render() enables it only for the second pass, then hides it again.\n  this->dataPtr->visual->SetVisible(false);'
assert text.count(old)==1
source.write_text(text.replace(old,new))
(CACHE/'build').mkdir()
out=ROOT/'canvas_control01';out.mkdir(exist_ok=False)
(out/'plan.json').write_text(json.dumps(dict(scored_units=0,
    hypothesis='internal canvas is visible in first physical render only',
    intervention='only initial canvas visibility true to false; no sensor/shader changes',
    controls='two archived poses, three frames per pose, original publisher and renderer shaders',
    required=['actual paired library identity','first equals later frames within 20um',
              'no first-only false finite points','later frame equals prior baseline within 20um'],
    capture_s=90,cleanup_s=40,attempts=2),indent=2))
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
