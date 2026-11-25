"""Installed package regression with explicit unit-test fixture discovery.

Attempt01 enabled ROS launch auto-discovery, which imported unrelated sibling
files before their fixtures were available. Disable that plugin discovery for
these ordinary unit tests, and do not load source-root adding conftests.
Attempt02 also needed the perception test-only fixture directory containing
pickup_continuation_fixtures.py. Assertions and the expected exact ID multiset
remain unchanged. No package source root is inserted.
"""
from pathlib import Path
import datetime
import json
import os
import sys
import time
import xml.etree.ElementTree as ET
root = Path(__file__).resolve().parent
original = ET.parse(root/'installed03/tests.xml')
classes = sorted({row.attrib['classname'] for row in original.iter('testcase')})
workspace = Path(json.loads((root/'commands03.json').read_bytes())['cwd'])
files = [workspace/(name.replace('.', '/')+'.py') for name in classes]
output = root/'installed03_reproduction03'
output.mkdir(exist_ok=False)
fixtures = [workspace/'src'/name/'test' for name in ['luggage_planning', 'luggage_mapping', 'luggage_gazebo', 'luggage_perception']]
fixtures.append(workspace/'scripts/production')
assert all(path.is_dir() for path in fixtures)
for path in reversed(fixtures):
    sys.path.insert(0, str(path))
os.environ['PYTHONPATH'] = os.pathsep.join(map(str, fixtures))+os.pathsep+os.environ.get('PYTHONPATH', '')
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
args = ['-q', '--noconftest', '--rootdir='+str(workspace), *map(str, files), '--junitxml='+str(output/'tests.xml')]
record = dict(invocation=sys.argv, pytest_args=args, cwd=str(workspace),
    installed_pythonpath=os.environ['PYTHONPATH'], fixture_roots=list(map(str, fixtures)),
    started_at=datetime.datetime.now().astimezone().isoformat(),
    reason='Explicit fixture-only unit test discovery and installed import audit; previous failed invocation retained')
(output/'execution.json').write_text(json.dumps(record, indent=2)+'\n')
import pytest
began = time.monotonic()
code = pytest.main(args)
loaded = {name: str(Path(module.__file__).resolve()) for name, module in list(sys.modules.items())
    if name.split('.')[0] in ['luggage_gazebo','luggage_planning','luggage_mapping','luggage_description']
    and getattr(module, '__file__', None)}
source_imports = {name:path for name,path in loaded.items() if str(workspace/'src') in path}
record.update(exit_code=int(code), elapsed_s=time.monotonic()-began,
    finished_at=datetime.datetime.now().astimezone().isoformat(), loaded_product_modules=loaded,
    source_product_imports=source_imports)
(output/'execution.json').write_text(json.dumps(record, indent=2)+'\n')
assert code == 0, code
assert not source_imports, source_imports
repeated = ET.parse(output/'tests.xml')
ids = lambda tree: sorted((row.attrib['classname'], row.attrib['name']) for row in tree.iter('testcase'))
assert ids(original) == ids(repeated)
comparison = dict(matched_test_ids=len(ids(repeated)), exact_multiset_match=True, product_source_imports=0,
    loaded_product_module_count=len(loaded))
(output/'comparison.json').write_text(json.dumps(comparison, indent=2)+'\n')
print(json.dumps(comparison))
