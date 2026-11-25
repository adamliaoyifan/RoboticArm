"""Offline mesh audit; nonclosed meshes cannot supply inside/outside authority."""
import hashlib
import json
from pathlib import Path
import trimesh
root = Path(__file__).resolve().parent
freeze = json.loads((root/'freeze03.json').read_bytes())
base = Path(freeze['workspace'])/'src/luggage_gazebo/models/airport_container_real/meshes'
rows = []
for name in ['container_collision.stl', 'container_collision_physics.stl']:
    path = base/name
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    assert freeze['files'][str(path)] == sha
    mesh = trimesh.load(path, force='mesh', process=True)
    rows.append(dict(path=str(path), sha256=sha, vertices=len(mesh.vertices), faces=len(mesh.faces),
        watertight=bool(mesh.is_watertight), winding_consistent=bool(mesh.is_winding_consistent), bounds=mesh.bounds.tolist()))
result = dict(scope='offline simulator-asset audit only; no measured deployment authority, no inside/outside classification',
    trimesh_version=trimesh.__version__, rows=rows)
output = root/'analysis05/model_integrity.json'
assert not output.exists()
output.write_text(json.dumps(result, indent=2)+'\n')
print(json.dumps(result))
