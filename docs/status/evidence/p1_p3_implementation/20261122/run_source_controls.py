"""Run focused source controls against installed ROS types; no live effects."""
import os
from pathlib import Path
import sys
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
root=Path.cwd()
packages=('luggage_description','luggage_mapping','luggage_gazebo','luggage_planning','luggage_packing','luggage_perception')
sys.path[:0]=[str(root/'src'/p) for p in packages]+[str(root/'src'/p/'test') for p in packages]
os.environ['OBSERVER_CORE_CLI']='/tmp/p1-p3-observer-core/observer_cli'
import pytest
raise SystemExit(pytest.main(['-q','--tb=short',*sys.argv[1:]]))
