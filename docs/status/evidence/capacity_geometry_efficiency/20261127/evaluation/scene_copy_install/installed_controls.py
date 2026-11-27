"""Verify installed phase-scene behavior and exact affected-test membership."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET


workspace = Path('/tmp/elfin-phase-scene-copy-20261127')
root = Path(__file__).resolve().parent
previous = root.parent / 'analysis_scene_materialization'
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output', type=Path, required=True)
output = parser.parse_args().output.resolve()
output.mkdir(exist_ok=False)
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
os.environ['G_INGRESS_TEST_MODE'] = 'installed'
for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[name] = '1'
fixture_paths = [workspace / 'src' / package / 'test' for package in
                 ('luggage_planning', 'luggage_perception', 'luggage_mapping',
                  'luggage_packing', 'luggage_gazebo')]
sys.path[:0] = list(map(str, fixture_paths))
expected = []
source_hashes = {}
for name in ('focused03.xml', 'related02.xml'):
    path = previous / name
    source_hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    for row in ET.parse(path).iter('testcase'):
        expected.append(row.attrib['classname'].replace('.', '/') + '.py::' + row.attrib['name'])
assert len(expected) == len(set(expected)) == 106
files = sorted({str(workspace / row.split('::')[0]) for row in expected})

import pytest


class Records:
    def __init__(self):
        self.collected = []
        self.reports = []

    def pytest_collection_finish(self, session):
        self.collected = [item.nodeid for item in session.items]
        (output / 'collected.json').write_text(json.dumps(self.collected, indent=2) + '\n')

    def pytest_runtest_logreport(self, report):
        self.reports.append(dict(nodeid=report.nodeid, when=report.when,
                                 outcome=report.outcome))


records = Records()
arguments = ['-q', '--noconftest', '--rootdir=' + str(workspace), *files,
             '--junitxml=' + str(output / 'tests.xml')]
(output / 'command.json').write_text(json.dumps(dict(
    argv=sys.argv, pytest=arguments, expected=sorted(expected), sources=source_hashes,
    script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()), indent=2) + '\n')
began = time.monotonic()
code = pytest.main(arguments, plugins=[records])
product_names = {'luggage_planning', 'luggage_perception', 'luggage_mapping',
                 'luggage_packing', 'luggage_gazebo', 'luggage_description'}
loaded = {name: str(Path(module.__file__).resolve())
          for name, module in list(sys.modules.items())
          if name.split('.')[0] in product_names and getattr(module, '__file__', None)}
outside = {name: path for name, path in loaded.items()
           if not Path(path).is_relative_to(workspace / 'install-production')}
calls = [row['nodeid'] for row in records.reports
         if row['when'] == 'call' and row['outcome'] == 'passed']
passed = (code == 0 and not outside and loaded
          and sorted(records.collected) == sorted(expected) == sorted(calls)
          and all(row['outcome'] == 'passed' for row in records.reports))
result = dict(passed=bool(passed), exit_code=int(code), elapsed_s=time.monotonic()-began,
              expected=len(expected), collected=len(records.collected), passed_calls=len(calls),
              reports=records.reports, loaded_product_modules=loaded,
              noninstalled_product_imports=outside)
(output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps({key: result[key] for key in
                  ('passed', 'exit_code', 'elapsed_s', 'expected', 'collected', 'passed_calls')}))
raise SystemExit(0 if passed else int(code) or 1)
