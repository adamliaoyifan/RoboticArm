import sys
from pathlib import Path
root=Path.cwd()
import luggage_gazebo
luggage_gazebo.__path__.insert(0,str(root/'src/luggage_gazebo/luggage_gazebo'))
sys.path[:0]=[str(root/'src'/p/'test') for p in ('luggage_gazebo','luggage_planning','luggage_perception')]
import pytest
raise SystemExit(pytest.main(['-q','src/luggage_gazebo/test/test_container_observation_capture.py']))
