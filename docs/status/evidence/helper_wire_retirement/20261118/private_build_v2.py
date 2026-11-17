"""Build changed package in a disposable complete prefix; never install to shared."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

root = Path(__file__).resolve().parents[5]
evidence = Path(__file__).resolve().parent
paths = json.loads((evidence/'private_paths.json').read_text())
prefix = Path(paths['prefix'])
build = Path(paths['build'])
shared = root/'install-production'
build = build.with_name('build_v2')
if build.exists():
    raise SystemExit('private build v2 exists')
commands = [
    ['cmake', '-S', str(root/'src/luggage_planning'), '-B', str(build),
     '-DCMAKE_INSTALL_PREFIX='+str(prefix/'luggage_planning'), '-DBUILD_TESTING=OFF',
     '-DCMAKE_BUILD_TYPE=Release', '-Dluggage_msgs_DIR='+str(prefix/'luggage_msgs/share/luggage_msgs/cmake')],
    ['cmake', '--build', str(build), '-j2'],
    ['cmake', '--install', str(build)],
]
# local_setup is relocatable and avoids recorded parent workspace overlays.
for command in commands:
    argv = ['env', '-u', 'PYTHONPATH', '-u', 'AMENT_PREFIX_PATH', '-u', 'COLCON_PREFIX_PATH',
            '-u', 'CMAKE_PREFIX_PATH', '-u', 'LD_LIBRARY_PATH', '-u', 'VIRTUAL_ENV', '-u', 'CONDA_PREFIX',
            'PATH=/usr/bin:/bin:/opt/ros/humble/bin', 'bash', '--noprofile', '--norc', '-c',
            'source /opt/ros/humble/setup.bash; source "$1/local_setup.bash"; shift; exec "$@"',
            'private-build', str(prefix), *command]
    print(json.dumps(argv), flush=True)
    subprocess.run(argv, cwd=root, check=True)
sys.path.insert(0, str(root/'scripts/production'))
from module_layout import prune_relocated_modules
print(json.dumps({'pruned': prune_relocated_modules(root, prefix)}), flush=True)
print('private planning build/install completed', flush=True)
