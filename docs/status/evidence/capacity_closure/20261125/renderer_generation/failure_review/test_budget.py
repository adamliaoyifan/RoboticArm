"""Source-bound focused regression; install-bound regression follows a new build."""
import os
from pathlib import Path
import sys

root=Path('/home/adamliao/work/elfin_humble_ws')
fixtures=[root/'src'/p/'test' for p in ('luggage_planning','luggage_perception','luggage_gazebo','luggage_mapping','luggage_packing')]
sys.path[:0]=[str(root/'src/luggage_gazebo'), *map(str,fixtures)]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
import pytest
raise SystemExit(pytest.main(['-q','--noconftest',str(root/'src/luggage_gazebo/test/test_operation_pickup_recovery.py'),*sys.argv[1:]]))
