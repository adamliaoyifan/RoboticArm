"""Controls use installed product modules; source test directories supply fixtures."""
import os
from pathlib import Path
import sys
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
root=Path.cwd()
packages=('luggage_description','luggage_mapping','luggage_gazebo','luggage_planning','luggage_packing','luggage_perception')
sys.path[:0]=[str(root/'src'/p/'test') for p in packages]
from ament_index_python.packages import get_package_prefix
os.environ['OBSERVER_CORE_CLI']=str(Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_cli')
import luggage_mapping.observer, luggage_gazebo.operation_pickup
import luggage_planning.joint_operation.container_observation, luggage_description.container_structure
for module in (luggage_mapping.observer,luggage_gazebo.operation_pickup,
               luggage_planning.joint_operation.container_observation,luggage_description.container_structure):
    assert Path(module.__file__).resolve().is_relative_to(root/'install-production'),module.__file__
import pytest
import json
import time
record_path=os.environ.get('ELFIN_CONTROL_RUN_RECORD')
started=time.monotonic()
result=pytest.main(['-q','--tb=short',*sys.argv[1:]])
imports={name:module.__file__ for name,module in tuple(sys.modules.items())
    if name.split('.')[0] in packages and getattr(module,'__file__',None)}
source_imports={name:path for name,path in imports.items()
    if not Path(path).resolve().is_relative_to(root/'install-production')}
if record_path:
    Path(record_path).write_text(json.dumps(dict(argv=sys.argv,mode='installed',exit_code=result,
        elapsed_s=time.monotonic()-started,imports=imports,source_imports=source_imports),indent=2)+'\n')
assert not source_imports,source_imports
raise SystemExit(result)
