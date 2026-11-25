"""Installed product tests with test-only fixture paths and import provenance."""
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
base = root.parent
workspace = Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
old = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_closure/20261125/engineering/g2/installed01/tests.xml')
# Same scoped regression as the previous accepted entry engineering version,
# plus the new ledger/report controls. Collection identities are saved first.
classes = sorted({r.attrib['classname'] for r in ET.parse(old).iter('testcase')})
files = [workspace/(name.replace('.','/')+'.py') for name in classes]
files += [workspace/'scripts/production'/name for name in
          ('test_box_timing.py','test_timing_report.py','test_capacity_report.py','test_native_timing.py')]
files.append(workspace/'src/luggage_planning/test/test_joint_operation_ik_recording.py')
files.append(workspace/'scripts/production/test_runtime_metrics.py')
files.append(workspace/'src/luggage_planning/test/test_joint_operation_certification.py')
files = sorted(set(files))
output = root/'installed02'; output.mkdir(exist_ok=False)
fixtures = [workspace/'src'/p/'test' for p in
            ('luggage_planning','luggage_mapping','luggage_gazebo','luggage_perception','luggage_packing')]
fixtures += [workspace/'scripts/production']
sys.path[:0] = list(map(str,fixtures))
os.environ['PYTHONPATH'] = os.pathsep.join(map(str,fixtures))+os.pathsep+os.environ.get('PYTHONPATH','')
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
os.environ['G_INGRESS_TEST_MODE'] = 'installed'
import pytest
class Collection:
    def pytest_collection_finish(self, session):
        (output/'collected.json').write_text(json.dumps([i.nodeid for i in session.items],indent=2)+'\n')
args=['-q','--noconftest','--rootdir='+str(workspace),*map(str,files),'--junitxml='+str(output/'tests.xml')]
args += [str(workspace/'src/luggage_planning/test/test_joint_operation_planner.py')+'::'+name for name in (
    'test_scored_candidate_keeps_certification_reserve_after_search_slice',
    'test_scored_candidate_certification_reserve_never_extends_request_deadline',
    'test_scored_candidate_late_geometry_cannot_use_certification_reserve')]
(output/'command.json').write_text(json.dumps(dict(argv=sys.argv,pytest=args),indent=2)+'\n')
began=time.monotonic();code=pytest.main(args,plugins=[Collection()])
loaded={name:str(Path(module.__file__).resolve()) for name,module in list(sys.modules.items())
    if name.split('.')[0] in ('luggage_gazebo','luggage_planning','luggage_mapping','luggage_packing','luggage_perception','luggage_description')
    and getattr(module,'__file__',None)}
wrong={name:path for name,path in loaded.items() if str(workspace/'install-production') not in path}
record=dict(exit_code=int(code),elapsed_s=time.monotonic()-began,loaded_product_modules=loaded,
            noninstalled_product_imports=wrong)
(output/'execution.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(dict(exit_code=int(code),loaded_modules=len(loaded),noninstalled=wrong)))
raise SystemExit(int(code) or int(bool(wrong)))
