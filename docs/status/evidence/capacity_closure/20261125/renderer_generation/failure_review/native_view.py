"""Real native view Action boundary with the existing synthetic actuator fixture."""
import os
from pathlib import Path
import sys
root=Path('/home/adamliao/work/elfin_humble_ws')
installed=Path('/home/adamliao/.cache/elfin-capacity-renderer-20261125')
out=Path(__file__).resolve().parent
sys.path[:0]=[str(root/'src/luggage_gazebo'),*[str(root/'src'/p/'test') for p in
    ('luggage_planning','luggage_perception','luggage_gazebo','luggage_mapping','luggage_packing')]]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
for key,value in [('ENDPOINT','grasp_local_check_node'),('CONNECTOR','snapshot_joint_path_node'),('CERTIFIER','validate_route_node')]:
    os.environ['JOINT_NATIVE_'+key+'_EXECUTABLE']=str(installed/'install-production/luggage_planning/lib/luggage_planning'/value)
os.environ['JOINT_ENDPOINT_EVIDENCE_DIR']=str(out/'native_view01')
import pytest
raise SystemExit(pytest.main(['-q','--noconftest',
    str(root/'src/luggage_planning/test/test_pickup_view_execution_native.py')+'::test_long_task_allowance_is_bounded_before_actual_view_action',
    '--junitxml='+str(out/'native_view01.xml')]))
