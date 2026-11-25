"""Isolated first-pass readback; no product sensor or map-policy mutation."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parent
CACHE=Path('/home/adamliao/.cache/elfin-rendering-raster-trace-20261126')
OUT=ROOT/'raster_trace01'
OUT.mkdir();CACHE.mkdir()
plan=dict(scored_units=0,worlds=2,frames_per_world=3,texture_frames=1,
    budget=dict(wall_s=900,retained_bytes=1073741824,capture_s=90,cleanup_s=40),
    inputs='unchanged projection_control01 current/old plane, indexed publisher, original V2 stencil',
    intervention='first-render readback of three RGB32F textures plus actual view/projection matrices; range algorithm unchanged',
    qualification='captured finite masks and XYZ bit-equal to projection_control01 at all three frames; actual library identities; zero residuals',
    outputs='all first-pass texels, view/projection matrices, optical FOV and texture dimensions, all output clouds, hashes',
    interpretation='compare finite SDF plane in each actual camera frame, exact requested UV and CPU replay; no causal claim from error-name equality',
    limit='texture readback perturbs timing; no performance/reliability/product claim or changed 20um gates')
(OUT/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
shutil.copytree('/home/adamliao/.cache/elfin-rendering-projection-20261126/source',CACHE/'source')
source=CACHE/'source/ogre/src/OgreGpuRays.cc'
text=source.read_text().replace('#include <gz/common/Mesh.hh>',
    '#include <cstdlib>\n#include <fstream>\n#include <iomanip>\n#include <vector>\n#include <gz/common/Mesh.hh>')
start='''  Ogre::SceneManager *sceneMgr = this->scene->OgreSceneManager();

  sceneMgr->_suppressRenderStateChanges(true);'''
replacement='''  Ogre::SceneManager *sceneMgr = this->scene->OgreSceneManager();
  // Diagnostic binary only; one bounded first-frame readback per process.
  static bool traceWritten = false;
  const char *traceDirectory = std::getenv("ELFIN_RENDERER_TRACE_DIR");

  sceneMgr->_suppressRenderStateChanges(true);'''
assert text.count(start)==1
text=text.replace(start,replacement)
anchor='''        this->dataPtr->ogreCamera, false);
  }

  if (this->dataPtr->textureCount > 1)'''
instrument='''        this->dataPtr->ogreCamera, false);
    if (traceDirectory && !traceWritten)
    {
      const unsigned width = this->dataPtr->w1st;
      const unsigned height = this->dataPtr->h1st;
      std::vector<float> pixels(width * height * 3);
      Ogre::PixelBox box(width, height, 1, Ogre::PF_FLOAT32_RGB, pixels.data());
      this->dataPtr->firstPassTextures[i]->getBuffer()->blitToMemory(box);
      const std::string stem = std::string(traceDirectory) + "/camera" + std::to_string(i);
      std::ofstream binary(stem + ".rgb32f", std::ios::binary);
      binary.write(reinterpret_cast<const char *>(pixels.data()), pixels.size()*sizeof(float));
      std::ofstream metadata(stem + ".json");
      metadata << std::setprecision(17) << "{\\\"width\\\":" << width
          << ",\\\"height\\\":" << height << ",\\\"camera\\\":" << i
          << ",\\\"aspect\\\":" << this->dataPtr->ogreCamera->getAspectRatio()
          << ",\\\"fovy\\\":" << this->dataPtr->ogreCamera->getFOVy().valueRadians()
          << ",\\\"tan_half_fov\\\":[" << tan(this->HFOV().Radian()/2.0)
          << ',' << tan(this->CosVertFOV()/2.0) << ']';
      const Ogre::Matrix4 matrices[] = {this->dataPtr->ogreCamera->getViewMatrix(),
          this->dataPtr->ogreCamera->getProjectionMatrix()};
      const char *names[] = {"view", "projection"};
      for (unsigned m=0; m<2; ++m) {
        metadata << ",\\\"" << names[m] << "\\\":[";
        for (unsigned row=0; row<4; ++row) for (unsigned col=0; col<4; ++col) {
          if (row || col) metadata << ',';
          metadata << matrices[m][row][col];
        }
        metadata << ']';
      }
      metadata << "}\\n";
      if (!binary || !metadata) throw std::runtime_error("RASTER_TRACE_WRITE_FAILED");
    }
  }
  if (traceDirectory) traceWritten = true;

  if (this->dataPtr->textureCount > 1)'''
assert text.count(anchor)==1
source.write_text(text.replace(anchor,instrument))
(OUT/'source_sha256.json').write_text(json.dumps({str(source):hashlib.sha256(source.read_bytes()).hexdigest()},indent=2)+'\n')
(CACHE/'build').mkdir()
commands=[['cmake',str(CACHE/'source'),'-DCMAKE_INSTALL_PREFIX='+str(CACHE/'install'),
    '-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF','-DSKIP_ogre2=ON','-DSKIP_optix=ON',
    '-DCMAKE_DISABLE_FIND_PACKAGE_IgnOGRE2=ON'],
    ['cmake','--build','.', '--target','ignition-rendering6-ogre','--parallel','4'],
    ['cmake','--install','.']]
(OUT/'build_commands.json').write_text(json.dumps(commands,indent=2)+'\n')
for i,command in enumerate(commands):
    with (OUT/f'build{i:02}.log').open('x') as log:
        result=subprocess.run(command,cwd=CACHE/'build',stdout=log,stderr=subprocess.STDOUT,timeout=600)
    print(i,result.returncode,flush=True)
    if result.returncode:raise RuntimeError('BUILD_FAILED')
