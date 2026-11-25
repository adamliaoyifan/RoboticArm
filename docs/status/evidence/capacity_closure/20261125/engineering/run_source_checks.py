"""Source-mode tests; ROS generated interfaces come from production/run.sh."""
import os
from pathlib import Path
import sys
root = Path(__file__).resolve().parents[6]
packages = ('luggage_description', 'luggage_mapping', 'luggage_packing', 'luggage_planning', 'luggage_gazebo', 'luggage_perception', 'st09_contracts')
sys.path[:0] = [str(root/'src'/p) for p in packages] + [str(root/'src'/p/'test') for p in ('luggage_planning','luggage_gazebo','luggage_mapping','luggage_perception','luggage_packing')]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD'] = '1'
import luggage_planning.joint_operation.atlas_activation as atlas
print('source-root:', root, 'atlas:', atlas.__file__, flush=True)
import pytest
raise SystemExit(pytest.main(sys.argv[1:]))
