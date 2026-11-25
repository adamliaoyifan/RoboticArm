import os,sys
from pathlib import Path
r=Path('/home/adamliao/work/elfin_humble_ws')
sys.path[:0]=[str(r/'scripts/production'),*[str(r/'src'/p/'test') for p in ('luggage_planning','luggage_perception','luggage_gazebo','luggage_mapping','luggage_packing')]]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
import pytest
raise SystemExit(pytest.main(['-q','--noconftest',*[str(r/'scripts/production'/n) for n in ('test_simulation.py','test_failure_window.py','test_capture_readiness.py','test_observation_snapshots.py')],*sys.argv[1:]]))
