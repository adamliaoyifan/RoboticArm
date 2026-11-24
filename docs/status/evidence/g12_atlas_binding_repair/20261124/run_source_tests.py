import os,sys
from pathlib import Path
root=Path('/home/adamliao/.cache/elfin-g12-atlas-binding')
for name in ('luggage_description','luggage_planning','luggage_gazebo','luggage_perception','luggage_packing'):
    sys.path.insert(0,str(root/'src'/name))
    sys.path.insert(0,str(root/'src'/name/'test'))
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
import pytest
raise SystemExit(pytest.main(sys.argv[1:]))
