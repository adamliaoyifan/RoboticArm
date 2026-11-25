"""Real native view Action boundary with the existing synthetic actuator fixture."""
import os,json
from pathlib import Path
import sys
root=Path('/home/adamliao/.cache/elfin-capacity-clock-20261126')
installed=Path('/home/adamliao/.cache/elfin-capacity-clock-20261126')
out=Path(__file__).resolve().parent
sys.path[:0]=[*[str(root/'src'/p/'test') for p in
    ('luggage_planning','luggage_perception','luggage_gazebo','luggage_mapping','luggage_packing')]]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
os.environ['G_INGRESS_TEST_MODE']='installed'
os.environ['ROS_DOMAIN_ID']='175'
import pytest
code=pytest.main(['-q','--noconftest',str(root/'src/luggage_gazebo/test/test_acquisition_capture_native.py'),'--junitxml='+str(out/'native_capture01.xml')])

loaded={name:str(Path(module.__file__).resolve()) for name,module in list(sys.modules.items()) if name.split('.')[0] in ('luggage_gazebo','luggage_planning','luggage_mapping','luggage_packing','luggage_perception','luggage_description') and getattr(module,'__file__',None)}
wrong={name:path for name,path in loaded.items() if str(installed/'install-production') not in path}
(out/'native_capture_imports.json').write_text(json.dumps(dict(loaded=loaded,noninstalled=wrong),indent=2)+'\n')
raise SystemExit(int(code) or int(bool(wrong)))
