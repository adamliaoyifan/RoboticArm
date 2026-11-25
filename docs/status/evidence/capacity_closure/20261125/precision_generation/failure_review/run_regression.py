"""Source behavioral controls; source/installed evidence are explicitly separate."""
from pathlib import Path
import os,sys,json,hashlib
r=Path(__file__).resolve().parent
w=Path('/home/adamliao/work/elfin_humble_ws')
sys.path[:0]=[str(w/'src/luggage_planning'),str(w/'src/luggage_planning/test'),str(w/'src/luggage_gazebo/test'),str(w/'src/luggage_perception/test'),str(w/'src/luggage_packing/test'),str(w/'src/luggage_mapping/test')]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
import pytest
import luggage_planning.joint_operation.planner as product
out='controls_regression03'
(r/(out+'_identity.json')).write_text(json.dumps(dict(file=product.__file__,sha256=hashlib.sha256(Path(product.__file__).read_bytes()).hexdigest()),indent=2)+'\n')
raise SystemExit(pytest.main(['-q','--noconftest',*[str(w/'src/luggage_planning/test'/name) for name in ('test_joint_operation_planner.py','test_search_schedule.py','test_search_coverage.py','test_joint_operation_certification.py','test_preparation_refresh.py')],'--junitxml='+str(r/(out+'.xml'))]))
