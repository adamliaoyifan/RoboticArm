#!/usr/bin/env python3
"""Record exact test members and the isolated development module identity."""
import hashlib
import json
import os
from pathlib import Path
import sys

os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
workspace = Path('/tmp/elfin-phase-scene-copy-20261127')
tests = workspace / 'src/luggage_planning/test'
sys.path[:0] = [str(tests.parent), str(tests), str(workspace / 'src/luggage_perception/test')]
import pytest
from luggage_planning.joint_operation import scenes

output = Path(__file__).parent
identity = Path(scenes.__file__).resolve()
assert identity == workspace / 'src/luggage_planning/luggage_planning/joint_operation/scenes.py'


class Records:
    def __init__(self):
        self.collected = []
        self.reports = []

    def pytest_collection_finish(self, session):
        self.collected = [item.nodeid for item in session.items]

    def pytest_runtest_logreport(self, report):
        self.reports.append({'nodeid': report.nodeid, 'when': report.when,
                             'outcome': report.outcome})


records = Records()
names = ['test_joint_operation_candidates.py', 'test_joint_operation_contracts.py',
         'test_joint_operation_scene_admission.py']
code = pytest.main(['--rootdir=' + str(workspace), '--confcutdir=' + str(tests),
                    '-q', '--junitxml=' + str(output / 'related02.xml'),
                    *[str(tests / name) for name in names]], plugins=[records])
with (output / 'related02.json').open('x') as stream:
    json.dump({'exit_code': code, 'collected': records.collected, 'reports': records.reports,
               'module': str(identity), 'module_sha256': hashlib.sha256(identity.read_bytes()).hexdigest(),
               'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}, stream, indent=2)
raise SystemExit(code)
