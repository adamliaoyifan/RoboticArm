import os,sys,json
from pathlib import Path
import xml.etree.ElementTree as ET
w=Path('/home/adamliao/.cache/elfin-capacity-clock-20261126')
r=Path(__file__).resolve().parent
sys.path.insert(0,str(w/'src/luggage_planning/test'))
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
for key,value in [('ENDPOINT','grasp_local_check_node'),('CONNECTOR','snapshot_joint_path_node'),('CERTIFIER','validate_route_node')]:
 os.environ['JOINT_NATIVE_'+key+'_EXECUTABLE']=str(w/'install-production/luggage_planning/lib/luggage_planning'/value)
os.environ['JOINT_ENDPOINT_EVIDENCE_DIR']=str(r/'native_ik')
import pytest
args=['-q','--noconftest',str(w/'src/luggage_planning/test/test_joint_operation_aperture_native.py')+'::test_native_ik_chooses_seed_nearest_legal_full_turn_equivalent','--junitxml='+str(r/'checks/native_ik.xml')]
(r/'checks/native_ik_command.json').write_text(json.dumps(args)+'\n')
code=pytest.main(args)
cases=list(ET.parse(r/'checks/native_ik.xml').iter('testcase'))
raise SystemExit(int(code) or int(len(cases)!=1 or any(list(c) for c in cases)))
