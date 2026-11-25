"""Source behavioral controls; source/installed evidence are explicitly separate."""
from pathlib import Path
import os,sys,json,hashlib
r=Path(__file__).resolve().parent
w=Path('/home/adamliao/work/elfin_humble_ws')
sys.path[:0]=[str(w/'src/luggage_planning'),str(w/'src/luggage_planning/test')]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
import pytest
import luggage_planning.joint_operation.planner as product
out=sys.argv[1]
(r/(out+'_identity.json')).write_text(json.dumps(dict(file=product.__file__,sha256=hashlib.sha256(Path(product.__file__).read_bytes()).hexdigest()),indent=2)+'\n')
raise SystemExit(pytest.main(['-q','--noconftest',str(w/'src/luggage_planning/test/test_joint_operation_planner.py'),'-k','scored_candidate','--junitxml='+str(r/(out+'.xml'))]))
