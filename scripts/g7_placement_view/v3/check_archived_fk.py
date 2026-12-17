"""Cross-check FK on every private archived J+ knot, without treating it as a live solve."""
import json
import os
from pathlib import Path
import shutil
import sys
from types import SimpleNamespace
import yaml

from luggage_planning.joint_operation.study_validation import project_path
from luggage_planning.motion.offline_ik import Urdf
from plus_directed import audit_path


source = Path(os.environ['PRIMARY'])/'docs/status/evidence/g10-algo-71192c84/result/live/plus-live/preparation'
description = yaml.safe_load((source/'study.yaml').read_text())['plane_study']['ros__parameters']['robot_description']
urdf = Urdf(description)
model = SimpleNamespace(urdf=urdf, path=urdf.path_to('suction_contact_frame'))
for legs in (source/'study').glob('*/legs'):
    folder = Path(sys.argv[1])/legs.parent.name
    shutil.copytree(legs, folder/'legs')
    trace = []
    for name in ('align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat'):
        leg = json.loads((legs/(name+'.json')).read_text())
        leg['joint_names'] = tuple(leg['joint_names'])
        leg['knots'] = [SimpleNamespace(**k) for k in leg['knots']]
        trace.append(SimpleNamespace(**leg))
    path = project_path(SimpleNamespace(legs=trace), model)
    (folder/'path.json').write_text(json.dumps(path, allow_nan=False))
    print(folder.name, audit_path(folder, description))
