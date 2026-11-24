"""Development-only changed-scope tests; installed controls are a separate gate."""
import os
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[5]
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
for name in ('luggage_planning','luggage_gazebo'):
    sys.path.insert(0,str(root/'src'/name))
import pytest
raise SystemExit(pytest.main(sys.argv[1:]))
