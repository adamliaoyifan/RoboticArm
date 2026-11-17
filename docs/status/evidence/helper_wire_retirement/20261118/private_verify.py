"""Invoke the existing install checker / focused behaviours in private prefix."""
import json
from pathlib import Path
import subprocess
import sys

root=Path(__file__).resolve().parents[5]
evidence=Path(__file__).resolve().parent
paths=json.loads((evidence/'private_paths.json').read_text())
mode=sys.argv[1]
if mode=='install':
    command=['python3','scripts/production/check_install.py','--prefix',paths['prefix'],
             '--output',str(evidence/'private_install_result.json')]
elif mode=='behavior':
    command=['env','PYTEST_DISABLE_PLUGIN_AUTOLOAD=1','python3',str(evidence/'installed_behavior.py')]
elif mode=='compatibility':
    command=['python3',str(evidence/'retained_cli.py')]
else:
    raise SystemExit('unknown mode')
argv=['env','-u','PYTHONPATH','-u','AMENT_PREFIX_PATH','-u','COLCON_PREFIX_PATH',
      '-u','CMAKE_PREFIX_PATH','-u','LD_LIBRARY_PATH','-u','VIRTUAL_ENV','-u','CONDA_PREFIX',
      'PATH=/usr/bin:/bin:/opt/ros/humble/bin','bash','--noprofile','--norc','-c',
      'source /opt/ros/humble/setup.bash; source "$1/local_setup.bash"; shift; exec "$@"',
      'private-verification',paths['prefix'],*command]
print(json.dumps(argv),flush=True)
raise SystemExit(subprocess.call(argv,cwd=root))
