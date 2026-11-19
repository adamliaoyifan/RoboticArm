"""Compare full collected node IDs with JUnit module/class/function identities."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(__file__).parent
collected = [s.strip() for s in (root/'offline_final/collect.log').read_text().splitlines()
             if s.startswith(('src/','scripts/')) and '::' in s]
expected = {}
for nodeid in collected:
    module, *members = nodeid.split('::')
    classname = module.removesuffix('.py').replace('/', '.')
    classname += ''.join('.'+name for name in members[:-1])
    expected[(classname, members[-1])] = nodeid
cases = list(ET.parse(root/'offline_final/tests.xml').iter('testcase'))
actual = [(c.attrib['classname'], c.attrib['name']) for c in cases]
bad = [c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
report = dict(collected=len(collected), executed=len(actual),
              missing=[expected[k] for k in sorted(set(expected)-set(actual))],
              extra=sorted(set(actual)-set(expected)), duplicates=len(actual)-len(set(actual)), bad=bad)
report['complete'] = (len(expected)==len(collected) and not any(
    report[k] for k in ('missing','extra','duplicates','bad')))
(root/'test_identity.json').write_text(json.dumps(report,indent=2)+'\n')
print(report)
assert report['complete']
