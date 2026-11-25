"""Real native view Action boundary with the existing synthetic actuator fixture."""
import os,json
from pathlib import Path
import sys
root=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
installed=Path('/home/adamliao/.cache/elfin-capacity-certreserve-20261126')
out=Path(__file__).resolve().parent
sys.path[:0]=[*[str(root/'src'/p/'test') for p in
    ('luggage_planning','luggage_perception','luggage_gazebo','luggage_mapping','luggage_packing')]]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
for key,value in [('ENDPOINT','grasp_local_check_node'),('CONNECTOR','snapshot_joint_path_node'),('CERTIFIER','validate_route_node')]:
    os.environ['JOINT_NATIVE_'+key+'_EXECUTABLE']=str(installed/'install-production/luggage_planning/lib/luggage_planning'/value)
os.environ['JOINT_ENDPOINT_EVIDENCE_DIR']=str(out/'native_map02')
os.environ['ELFIN_OBSERVER_FLOOR_EVIDENCE']=str(out/'native_floor02')
import pytest
code=pytest.main(['-q','--noconftest',
    str(root/'src/luggage_planning/test/test_joint_operation_observer_native.py')+'::test_stale_failure_capture_reads_real_owner_without_planning_admission',
    str(root/'src/luggage_planning/test/test_joint_operation_observer_native.py')+'::test_native_snapshot_future_stamp_is_not_clamped',
    str(root/'src/luggage_planning/test/test_joint_operation_observer_native.py')+'::test_native_bottom_layer_evidence_matches_committed_receipt',
    '--junitxml='+str(out/'native_map02.xml')])

import yaml
summary=yaml.safe_load((out/'native_floor02/summary.yaml').read_text())
assert summary['complete'] and summary['endpoints']>=1
loaded={name:str(Path(module.__file__).resolve()) for name,module in list(sys.modules.items()) if name.split('.')[0] in ('luggage_gazebo','luggage_planning','luggage_mapping','luggage_packing','luggage_perception','luggage_description') and getattr(module,'__file__',None)}
wrong={name:path for name,path in loaded.items() if str(installed/'install-production') not in path}
(out/'native_map02_imports.json').write_text(json.dumps(dict(loaded=loaded,noninstalled=wrong),indent=2)+'\n')
raise SystemExit(int(code) or int(bool(wrong)))
