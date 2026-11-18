"""Frozen offline suite for comparison names; no live/native owner tests."""
import argparse
import json
import os
from pathlib import Path
import sys
from datetime import datetime

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
parser = argparse.ArgumentParser()
parser.add_argument('phase', choices=('before','baseline','after'))
args = parser.parse_args()
evidence = OUT/args.phase
evidence.mkdir(exist_ok=False)
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key] = '1'
for manifest in sorted((ROOT/'src').glob('*/package.xml')):
    sys.path.insert(0,str(manifest.parent))
for package in ('luggage_planning','luggage_perception'):
    sys.path.insert(0,str(ROOT/'src'/package/'test'))

from ament_index_python import packages
original = packages.get_package_share_directory
shares = {p.parent.name:p.parent for p in (ROOT/'src').glob('*/package.xml')}
packages.get_package_share_directory = lambda name: str(shares[name]) if name in shares else original(name)

import pytest
test_paths = [
    'src/luggage_mapping/test',
    'src/luggage_planning/test/test_standalone_planning.py',
    'src/luggage_planning/test/test_runtime_constraint_reuse.py',
    'src/luggage_perception/test/test_grid_g_snapshot_port.py',
]
command = ['-q',*[str(ROOT/p) for p in test_paths],
    '--basetemp='+str(evidence/'cases'),
    '--junitxml='+str(evidence/'tests.xml'),
    '-o','cache_dir='+str(evidence/'pytest_cache')]
code = int(pytest.main(command))
import luggage_mapping.source
import luggage_mapping.snapshot
receipt = dict(phase=args.phase, checked_at=datetime.now().astimezone().isoformat(),
    command=command, exit_code=code, test_paths=test_paths,
    source_modules={m.__name__:m.__file__ for m in (luggage_mapping.source,luggage_mapping.snapshot)},
    source_share_override=True, plugin_autoload=False,
    scope='Offline existing unit tests; no nodes, native-owner processes or simulator.')
(evidence/'receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
print(json.dumps(receipt,indent=2))
raise SystemExit(code)
