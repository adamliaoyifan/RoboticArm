"""Optional reconstruction inputs, held separately from policy observations."""
import json
import math
from pathlib import Path

from .archive import canonical, digest


def _validate(scene, case):
    if (scene.get('schema') != 'packing_physical_scene_v1'
            or scene.get('case_digest') != digest(canonical(case.checksums()))
            or scene.get('frame_id') != 'container_link'):
        raise ValueError('PHYSICAL_SCENE_BINDING_MISMATCH')
    if not scene.get('source') or not isinstance(scene.get('objects'), list):
        raise ValueError('PHYSICAL_SCENE_SOURCE_REQUIRED')
    seen = set()
    for body in scene['objects']:
        for key, n in [('center_container', 3), ('quaternion_xyzw_container', 4),
                       ('dimensions', 3), ('center_of_mass_body', 3), ('inertia_body', 9)]:
            values = body.get(key)
            if (not isinstance(values, list) or len(values) != n
                    or not all(math.isfinite(v) for v in values)):
                raise ValueError('PHYSICAL_SCENE_INVALID_' + key.upper())
        if (not body.get('id') or body['id'] in seen or not body.get('source')
                or min(body['dimensions']) <= 0 or not body.get('contact_geometry')
                or not math.isclose(math.hypot(*body['quaternion_xyzw_container']), 1., abs_tol=1e-6)
                or not body.get('mass_kg', 0) > 0 or not body.get('friction', -1) >= 0):
            raise ValueError('PHYSICAL_SCENE_INCOMPLETE_BODY')
        seen.add(body['id'])


def write_physical_scene(path, case, *, source, objects):
    """An explicit empty list records a measured empty fixture. Never infer it from a map."""
    scene = dict(schema='packing_physical_scene_v1', frame_id='container_link',
                 case_digest=digest(canonical(case.checksums())), source=source, objects=objects)
    _validate(scene, case)
    identity = digest(canonical(scene))
    with Path(path).open('xb') as stream:
        stream.write(canonical(dict(scene, sha256=identity)) + b'\n')
    return identity


def read_physical_scene(path, case):
    scene = json.loads(Path(path).read_bytes())
    if scene.pop('sha256') != digest(canonical(scene)):
        raise ValueError('PHYSICAL_SCENE_CHECKSUM_MISMATCH')
    _validate(scene, case)
    return scene
