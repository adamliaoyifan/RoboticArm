"""Run existing behavioral controls with imports bound to isolated installation."""
import os
import sys
import json
from pathlib import Path

root=Path(__file__).resolve().parents[2]
installed=root/'install-plan-opt/luggage_planning/local/lib/python3.10/dist-packages'
evidence=Path(sys.argv[1])
for path in [installed,root/'src/luggage_perception/test',root/'src/luggage_mapping/test',root/'scripts/production']:
    sys.path.insert(0,str(path))
os.environ['PYTEST_DISABLE_PLUGIN_AUTOLOAD']='1'
import luggage_planning
assert Path(luggage_planning.__file__).resolve().is_relative_to(installed)
import pytest
result=pytest.main([str(root/'src/luggage_planning/test'/name) for name in (
    'test_operation_atlas_identity.py','test_demand_identity.py','test_contact_quality_reuse.py')]
    +['-q','--tb=short','--junitxml='+str(evidence/'installed_controls03.xml')])
origins={n:m.__file__ for n,m in sys.modules.items() if n.startswith('luggage_planning') and getattr(m,'__file__',None)}
assert all(Path(p).resolve().is_relative_to(installed) for p in origins.values())
(evidence/'installed_test_origins03.json').write_text(json.dumps(origins,indent=2)+'\n')
raise SystemExit(result)
