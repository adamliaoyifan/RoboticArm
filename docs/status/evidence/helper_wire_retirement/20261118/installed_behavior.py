"""Run unchanged focused behaviours against actual installed Python imports."""
import hashlib
import importlib
import json
from pathlib import Path
import shutil
import sys

root = Path(__file__).resolve().parents[5]
evidence = Path(__file__).resolve().parent
paths = json.loads((evidence/'private_paths.json').read_text())
prefix = Path(paths['prefix'])
tests = Path(paths['work'])/'installed_tests'
tests.mkdir(exist_ok=False)
rows=[]
for name in ('test_st09_typed_build.py', 'test_aperture_routing.py'):
    source=root/'src/luggage_planning/test'/name
    copied=tests/name
    shutil.copyfile(source,copied)
    rows.append(dict(source=str(source.relative_to(root)),copied=str(copied),sha256=hashlib.sha256(copied.read_bytes()).hexdigest()))
(evidence/'installed_test_inputs.json').write_text(json.dumps(rows,indent=2)+'\n')
for name in ('luggage_planning.place.place_service', 'luggage_planning.joint_operation.aperture_tool_geometry'):
    module=importlib.import_module(name)
    origin=Path(module.__file__).resolve()
    source=root/'src/luggage_planning'/Path(*name.split('.')).with_suffix('.py')
    assert origin.is_relative_to(prefix), origin
    assert source.read_bytes()==origin.read_bytes(), origin
    retired=('_copy_segments','_build_motion_messages') if name.endswith('place_service') else ('_mesh_path','fixed_tool_vertices')
    assert all(not hasattr(module,attribute) for attribute in retired)
import pytest
result=pytest.main(['-v',str(tests),'--confcutdir='+str(tests),'--junitxml='+str(evidence/'installed_behavior.junit.xml')])
origins={name:str(Path(module.__file__).resolve()) for name,module in list(sys.modules.items())
         if name.startswith('luggage_planning') and getattr(module,'__file__',None)}
(evidence/'installed_import_origins.json').write_text(json.dumps(origins,indent=2)+'\n')
assert all(Path(path).is_relative_to(prefix) for path in origins.values()), origins
raise SystemExit(result)
