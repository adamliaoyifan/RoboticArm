"""Installed product tests with test-only fixture paths and import provenance."""
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
base = root.parent
workspace = Path('/home/adamliao/.cache/elfin-capacity-clock-20261126')
files = [workspace/p for p in ('src/luggage_gazebo/test/test_operation_pickup_recovery.py', 'src/luggage_gazebo/test/test_sensor_window_progress.py', 'scripts/production/test_capture_readiness.py', 'src/luggage_planning/test/test_joint_operation_observer.py', 'src/luggage_gazebo/test/test_rigid_attachment.py', 'src/luggage_gazebo/test/test_attachment_worker.py', 'src/luggage_gazebo/test/test_acquisition_capture.py', 'scripts/production/test_suction_input_evidence.py')]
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
