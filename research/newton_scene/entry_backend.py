"""Version-pinned, process-local mesh contact experiment for Newton 1.6.1."""
from hashlib import sha256
from importlib.util import find_spec
from pathlib import Path
import runpy
import sys
from tempfile import TemporaryDirectory
from textwrap import indent

SOURCE = '3ae93d6fca86e5d6abf6e209e1fd6a88b8bba9cd2235980f7f6edd0c8888e5a7'

# Only the N01 fixtures: dynamic cargo first, static unit-scale ULD solids
# afterwards, with mesh origin at the cargo COM and outside the static solid.
ENTRY = """if use_bvh_for_sdf and dist < 0.0:
    lower = shape_collision_aabb_lower[sdf_shape]
    upper = shape_collision_aabb_upper[sdf_shape]
    bounded = wp.min(upper, wp.max(lower, point))
    if wp.length_sq(point - bounded) > 0.0:
        dist = -dist
        direction = -direction
if use_bvh_for_sdf and tri_shape < BODY_COUNT and sdf_shape >= BODY_COUNT:
    origin = wp.transform_get_translation(X_mesh_to_sdf)
    reach = point - origin
    if wp.length_sq(reach) > 0.0:
        hit = wp.mesh_query_ray(mesh_id_sdf, origin, reach, 1.00001)
        if hit.result and hit.sign > 0.0 and (1.0 - hit.t) * wp.length(reach) < contact_threshold:
            direction = hit.normal
            surface = wp.mesh_eval_position(mesh_id_sdf, hit.face, 1.0, 0.0)
            dist = wp.dot(point - surface, direction)
"""


# At an interior orthogonal projection the signed distance is exactly
# distance to the oriented plane. Normalizing a sub-ULP coordinate
# difference loses its direction. Winding is authoritative at signed zero.
FACE = """        if dist == 0.0 or (res.u > 1.e-5 and res.v > 1.e-5 and res.u + res.v < 0.99999):
            mesh = wp.mesh_get(mesh_id)
            v0 = mesh.points[mesh.indices[3 * res.face]]
            v1 = mesh.points[mesh.indices[3 * res.face + 1]]
            v2 = mesh.points[mesh.indices[3 * res.face + 2]]
            outward = wp.normalize(wp.cross(v1 - v0, v2 - v0))
            return wp.dot(world_pos - v0, outward), outward
"""


INTEGRATOR = Path('_src/solvers/kamino/_src/integrators/euler.py')
EULER = 'a07a2c85bdc67be13b12fedf7ade66c11f02e09c483630492a65401949591d62'

CONTACTS = Path('_src/solvers/kamino/_src/geometry/contacts.py')
CONTACTS_SOURCE = '417b5f9f70b27cbfeba3935166cf3bdb1b6c6867cbc29eb84366f9f820b7967f'

# PR-C: dual dynamic bodies act on one common contact anchor. The Jacobian
# wrench matrices (kinematics/jacobians.py) take the impulse application point
# per body from position_A/position_B; with distinct surface points the pair
# carries an internal couple that angular momentum conservation must absorb.
# A shared midpoint removes the couple structurally. Only the both-dynamic
# branch is touched: bid_1 >= 0 here, and bid_0 >= 0 selects two dynamic
# bodies (static shape0 would make A immovable and needs no correction).
ANCHORS = """            pos_A = p0_surf
            pos_B = p1_surf
            if bid_0 >= 0:
                pos_A = 0.5 * (p0_surf + p1_surf)
                pos_B = pos_A
"""
ANCHOR_MARKER = '            pos_A = p0_surf\n            pos_B = p1_surf\n'

# The increment in angular momentum is the world-frame torque impulse.
# The original semi-implicit twist predicts the rotation over this step.
# Rotate inverse inertia with that same increment to recover the end twist.
MOMENTUM = """    if alpha == 0.0:
        previous = wp.transform_get_rotation(p_i)
        current = wp.transform_get_rotation(p_i_n)
        delta_q = wp.normalize(current * wp.quat_inverse(previous))
        momentum = I_i @ wp.spatial_bottom(u_i) + dt * wp.spatial_bottom(w_i)
        omega_i_n = wp.quat_rotate(delta_q, inv_I_i @ wp.quat_rotate_inv(delta_q, momentum))
"""


def overlay(src, target, paths):
    """Make real temporary directories down to each replacement file."""
    target.mkdir()
    for item in src.iterdir():
        if item.name == '__pycache__':
            continue
        nested = [path[1:] for path in paths if path[0] == item.name]
        if not nested:
            (target/item.name).symlink_to(item)
        elif item.is_dir():
            overlay(item, target/item.name, nested)


def stage(root, bodies, *, common_anchors=False, cargo_shapes=None, capacity_trial=False):
    limit = 21 if capacity_trial else 6
    if not 1 <= bodies <= limit or (bodies >= 3 and not cargo_shapes):
        raise ValueError('registered capacity is six bodies; three or more need shape registration')
    package = Path(find_spec('newton').origin).parent
    relative = Path('_src/geometry/sdf_contact.py')
    data = (package/relative).read_bytes()
    if sha256(data).hexdigest() != SOURCE:
        raise ValueError('unverified Newton mesh kernel')
    euler = (package/INTEGRATOR).read_bytes()
    if sha256(euler).hexdigest() != EULER:
        raise ValueError('unverified Kamino integrator')
    paths = [relative.parts, INTEGRATOR.parts]
    contacts = None
    if common_anchors:
        contacts = (package/CONTACTS).read_bytes()
        if sha256(contacts).hexdigest() != CONTACTS_SOURCE:
            raise ValueError('unverified Kamino contact conversion')
        paths.append(CONTACTS.parts)
    overlay(package, root/'newton', paths)
    marker = '    # Return the new pose and twist'
    if euler.decode().count(marker) != 1:
        raise ValueError('ambiguous integrator path')
    (root/'newton'/INTEGRATOR).write_text(euler.decode().replace(marker, MOMENTUM+marker))
    if contacts is not None:
        text = contacts.decode()
        if text.count(ANCHOR_MARKER) != 1:
            raise ValueError('ambiguous anchor path')
        text = text.replace(ANCHOR_MARKER, ANCHORS)
        # Keep both geometric points for penetration checks. Export the moment
        # using the same anchor as the Jacobian, including static/dynamic swaps.
        prefix, kernel = text.split('def _convert_existing_contacts_kamino_to_newton(')
        changes = {
            '    newton_point0: wp.array[wp.vec3f],':
                '    anchor_a: wp.array[wp.vec3f],\n    anchor_b: wp.array[wp.vec3f],',
            'wp.transform_point(X_0, newton_point0[cid_out])':
                'wp.where(swap, anchor_b[cid], anchor_a[cid])',
            '                contacts_out.rigid_contact_point0,\n                model.shape_body,':
                '                contacts_in.position_A,\n                contacts_in.position_B,\n                model.shape_body,',
        }
        for before, after in changes.items():
            if kernel.count(before) != 1:
                raise ValueError(f'unverified wrench export: {before}')
            kernel = kernel.replace(before, after)
        (root/'newton'/CONTACTS).write_text(prefix+'def _convert_existing_contacts_kamino_to_newton('+kernel)
    target = root/'newton'/relative
    text = data.decode()
    marker = '                                point_world = wp.transform_point(X_sdf_ws, point)\n'
    if text.count(marker) != 2:
        raise ValueError('ambiguous mesh contact path')
    gradient = '        if dist > 0.0:\n            # Gradient points from surface'
    if text.count(gradient) != 1:
        raise ValueError('ambiguous gradient path')
    text = text.replace(gradient, FACE + gradient)
    entry = ENTRY.replace('BODY_COUNT', str(bodies))
    if cargo_shapes is not None:
        if (len(cargo_shapes) < bodies or len(set(cargo_shapes)) != len(cargo_shapes)
                or any(type(k) is not int or k < 0 for k in cargo_shapes)):
            raise ValueError('invalid moving shape IDs')
        moving = ' or '.join(f'tri_shape == {k}' for k in cargo_shapes)
        fixed = ' and '.join(f'sdf_shape != {k}' for k in cargo_shapes)
        entry = ENTRY.replace('tri_shape < BODY_COUNT and sdf_shape >= BODY_COUNT',
                              f'({moving}) and ({fixed})')
    hook = indent(entry, ' '*32)
    # The first kernel previously had no use for these arrays. Both
    # receive the same shape-local collision bounds in this release.
    before, after = text.split(marker, 1)
    local = hook.replace('shape_collision_aabb_', '_shape_collision_aabb_')
    target.write_text(before + local + marker + after.replace(marker, hook + marker))
    return target


if __name__ == '__main__':
    import json
    out = Path(sys.argv[1])
    info = json.loads((out/'manifest.json').read_text())
    if info['solver'] != 'Kamino' or info['floor_box'] is not None:
        raise ValueError('Kamino mesh comparison only')
    bodies = len(info.get('poses', [])) or (2 if info.get('lower_pose') else 1)
    registered = info.get('cargo_shapes')
    if registered is not None:
        if ('candidate_sha256' not in info or len(registered) != bodies
                or bool(info.get('common_anchors')) != (bodies > 1)):
            raise ValueError('unbound multi-body geometry or anchor policy')
    elif info.get('common_anchors') and (info.get('case') != 'stack' or 'candidate_sha256' in info
                                        or not info.get('lower_pose')):
        raise ValueError('shared anchors need a registered candidate or isolated stack')
    worker = 'boundary_newton.py' if 'segments' in info else 'drop_newton.py'
    with TemporaryDirectory(prefix='newton-entry-') as tmp:
        source = stage(Path(tmp), bodies, cargo_shapes=registered,
                       capacity_trial=info.get("case") == "truth-capacity" and worker == "boundary_newton.py",
                       common_anchors=info.get('common_anchors', False))
        sys.path.insert(0,tmp)
        import newton._src.geometry.sdf_contact as kernel
        import newton._src.solvers.kamino._src.integrators.euler as euler
        if info.get('common_anchors'):
            import newton._src.solvers.kamino._src.geometry.contacts as conversion
            patched = Path(tmp)/'newton'/CONTACTS
            if Path(conversion.__file__) != patched:
                raise ValueError('anchor experiment was not loaded')
            (out/'contacts_patch.sha256').write_text(sha256(patched.read_bytes()).hexdigest()+'\n')
        integrator = Path(tmp)/'newton'/INTEGRATOR
        if Path(euler.__file__) != integrator:
            raise ValueError('integrator experiment was not loaded')
        (out/'integrator.sha256').write_text(sha256(integrator.read_bytes()).hexdigest()+'\n')
        if Path(kernel.__file__) != source:
            raise ValueError('contact experiment was not loaded')
        (out/'kernel.sha256').write_text(sha256(source.read_bytes()).hexdigest()+'\n')
        runpy.run_path(str(Path(__file__).with_name(worker)),run_name='__main__')
