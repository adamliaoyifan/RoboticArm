"""Build paired unmodified/patched publishers against installed 6.9.0 ABI."""
import hashlib,json,shlex,subprocess
from pathlib import Path
r=Path(__file__).resolve().parent
original=(r/'GpuLidarSensor.cc').read_text()
patched=original.replace('  float angleStep =','  double angleStep =').replace('  float verticleAngleStep =','  double verticleAngleStep =')
patched=patched.replace('  float inclination = this->gpuRays->VerticalAngleMin().Radian();','')
patched=patched.replace('    float azimuth = this->gpuRays->AngleMin().Radian();','    const double inclination = this->gpuRays->VerticalAngleMin().Radian() + j*verticleAngleStep;')
patched=patched.replace('      // Index of current point, and the depth value at that point','      const double azimuth = this->gpuRays->AngleMin().Radian() + i*angleStep;\n      // Index of current point, and the depth value at that point')
patched=patched.replace('      azimuth += angleStep;','').replace('    inclination += verticleAngleStep;','')
patched=patched.replace('    (this->gpuRays->AngleMax() - this->gpuRays->AngleMin()).Radian() /\n    (this->gpuRays->RangeCount()-1);','    width > 1 ? (this->gpuRays->AngleMax() - this->gpuRays->AngleMin()).Radian() /\n    (width-1) : 0.0;')
patched=patched.replace('  double verticleAngleStep = (this->gpuRays->VerticalAngleMax() -\n      this->gpuRays->VerticalAngleMin()).Radian() /\n    (this->gpuRays->VerticalRangeCount()-1);','  double verticleAngleStep = height > 1 ? (this->gpuRays->VerticalAngleMax() -\n      this->gpuRays->VerticalAngleMin()).Radian() / (height-1) : 0.0;')
flags=shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','ignition-sensors6-gpu_lidar'],text=True))
flags=[f for f in flags if f!='-lignition-sensors6-gpu_lidar']
rows=[]
for label,text in [('original',original),('indexed',patched)]:
 folder=r/label;folder.mkdir(exist_ok=False)
 source=folder/'GpuLidarSensor.cc';source.write_text(text)
 library=folder/'libignition-sensors6-gpu_lidar.so.6.9.0'
 command=['c++','-shared','-fPIC','-O2','-Wl,-z,defs','-Wl,-soname,libignition-sensors6-gpu_lidar.so.6',str(source),'-o',str(library),*flags,'-lignition-sensors6-lidar','-lignition-sensors6-rendering','-lignition-common4-events']
 with (folder/'build.log').open('x') as out:result=subprocess.run(command,stdout=out,stderr=subprocess.STDOUT)
 rows.append(dict(label=label,argv=command,exit_code=result.returncode,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest()))
 (r/'build.json').write_text(json.dumps(rows,indent=2))
 if result.returncode:raise SystemExit(result.returncode)
 (folder/'libignition-sensors6-gpu_lidar.so.6').symlink_to(library.name)
 rows[-1]['library_sha256']=hashlib.sha256(library.read_bytes()).hexdigest()
(r/'build.json').write_text(json.dumps(rows,indent=2))
