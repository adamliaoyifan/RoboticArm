"""Constrain the free carry spline to visit the two prescreened sides of the door."""
from .curobo_peer import binding_sha256


def solve_leg(request, solve):
    if request['phase'] != 'carry':
        return solve(request, None)
    guide, = request['guide_seeds']
    if len(guide) not in (5, 6):
        raise ValueError('CUROBO_REQUIRED_PORTAL_GUIDES')
    outside, inside = len(guide)-4, len(guide)-2
    parts = (guide[:outside+1], guide[outside:inside+1], guide[inside:])
    path = []
    for index, rows in enumerate(parts):
        identity = binding_sha256([request['identity'], index, rows])
        part = dict(request, start=rows[0], goal=rows[-1], guide_seeds=[rows], identity=identity)
        reply = solve(part, index)
        if not reply['success']:
            return dict(reply, identity=request['identity'], positions=[])
        positions = reply['positions']
        positions[0], positions[-1] = rows[0], rows[-1]
        path.extend(positions[1:] if path else positions)
        if len(path) > 50000:
            raise ValueError('CUROBO_POINT_COUNT')
    return dict(identity=request['identity'], joint_names=request['joint_names'], success=True,
                reason='CUROBO_PORTAL_SECTIONS', positions=path)
