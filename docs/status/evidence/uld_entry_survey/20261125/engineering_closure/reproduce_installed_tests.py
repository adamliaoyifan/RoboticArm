"""One auditable installed-scope replay; exact IDs must equal earlier XML.

Earlier passing XML/logs exist but their argv was not separately saved. This
additional run repairs reproducibility, never replaces an earlier failure.
"""
from pathlib import Path
import datetime
import json
import subprocess
import time
import xml.etree.ElementTree as ET
root = Path(__file__).resolve().parent
original = ET.parse(root/'installed03/tests.xml')
classes = sorted({row.attrib['classname'] for row in original.iter('testcase')})
workspace = Path(json.loads((root/'commands03.json').read_bytes())['cwd'])
files = [workspace/(name.replace('.', '/')+'.py') for name in classes]
assert all(path.is_file() for path in files)
output = root/'installed03_reproduction'
output.mkdir(exist_ok=False)
argv = [str(workspace/'scripts/production/run.sh'), '/usr/bin/python3', '-m', 'pytest', '-q',
    *map(str, files), '--junitxml='+str(output/'tests.xml')]
record = dict(argv=argv, cwd=str(workspace), started_at=datetime.datetime.now().astimezone().isoformat(),
    reason='Restore auditable invocation for same installed test-ID set; prior results retained')
(output/'execution.json').write_text(json.dumps(record, indent=2)+'\n')
began = time.monotonic()
with (output/'stdout.log').open('x') as stdout, (output/'stderr.log').open('x') as stderr:
    result = subprocess.run(argv, cwd=workspace, stdout=stdout, stderr=stderr)
record.update(exit_code=result.returncode, elapsed_s=time.monotonic()-began,
    finished_at=datetime.datetime.now().astimezone().isoformat())
(output/'execution.json').write_text(json.dumps(record, indent=2)+'\n')
assert result.returncode == 0, result.returncode
repeated = ET.parse(output/'tests.xml')
ids = lambda tree: sorted((row.attrib['classname'], row.attrib['name']) for row in tree.iter('testcase'))
assert ids(original) == ids(repeated)
comparison = dict(matched_test_ids=len(ids(repeated)), exact_multiset_match=True)
(output/'comparison.json').write_text(json.dumps(comparison, indent=2)+'\n')
print(json.dumps(record | comparison))
