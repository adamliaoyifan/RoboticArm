"""Three installed native safety controls, one invocation each; no simulator."""
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
w=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
r=Path(__file__).resolve().parent
sys.path.insert(0,str(w/'src/luggage_planning/test'))
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
os.environ['JOINT_NATIVE_CERTIFIER_EXECUTABLE']=str(w/'install-production/luggage_planning/lib/luggage_planning/validate_route_node')
os.environ['JOINT_CERTIFICATION_EVIDENCE_DIR']=str(r/'native01')
import pytest
names=['test_whole_chain_native_certifies_all_original_legs_and_private_load_states',
       'test_released_world_obstacle_blocks_retreat_in_real_native_gate',
       'test_unknown_world_object_default_cannot_hide_payload_collision']
args=['-q','--noconftest',*[str(w/'src/luggage_planning/test/test_joint_operation_certification_native.py')+'::'+n for n in names],
      '--junitxml='+str(r/'checks/native01.xml')]
(r/'checks/native01_command.json').write_text(json.dumps(dict(argv=sys.argv,pytest=args,expected=names),indent=2)+'\n')
code=pytest.main(args)
tree=ET.parse(r/'checks/native01.xml'); cases=list(tree.iter('testcase'))
if len(cases)!=3 or any(list(c) for c in cases):code=1
raise SystemExit(int(code))
