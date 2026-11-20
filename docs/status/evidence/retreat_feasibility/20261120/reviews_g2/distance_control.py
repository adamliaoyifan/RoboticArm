"""Run archived distance helper without importing its ROS experiment side effects."""
import ast
import json
from pathlib import Path
import numpy as np
source = Path('docs/status/evidence/retreat_feasibility/20261120/claude_collect_g2/g1_g2_geometry.py')
function = next(node for node in ast.parse(source.read_text()).body
                if isinstance(node, ast.FunctionDef) and node.name == 'tri_set_distance')
namespace = {'np': np}
exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), 'exec'), namespace)
triangle = np.array([[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]])
actual = namespace['tri_set_distance'](np.array([[.2, .2, .04]]), triangle)
print(json.dumps({'expected_distance_m': .04, 'archived_result': actual,
                  'matches': bool(np.isclose(actual, .04))}))
assert np.isclose(actual, .2), 'Archived defect signature changed; review input identity'
