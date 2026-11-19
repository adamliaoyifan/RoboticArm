"""Same behavioral counterexample on archived G1 and current preparation."""
from pathlib import Path
import importlib.util
import json
import runpy
import sys
import time

runpy.run_path('scripts/production/test_source.py')
root=Path(__file__).resolve().parent
mode=sys.argv[1]
if mode.startswith('g1'):
    name='luggage_planning.joint_operation.preparation'
    spec=importlib.util.spec_from_file_location(name,root/'g1_preparation.py')
    module=importlib.util.module_from_spec(spec)
    sys.modules[name]=module
    spec.loader.exec_module(module)
import pytest
start=time.monotonic()
result=pytest.main(['-q','--junitxml',str(root/(mode+'.xml')),
    'src/luggage_planning/test/test_preparation_contact_opportunities.py::test_alternate_verified_contact_reaches_native_before_eight_branch_cap[8]'])
(root/(mode+'.json')).write_text(json.dumps(dict(mode=mode,exit_code=result,
    elapsed_s=time.monotonic()-start,expected_exit_code=1 if mode.startswith('g1') else 0,
    scope='real preparation/planner with controlled native refusal; no live motion'),indent=2)+'\n')
raise SystemExit(result)
