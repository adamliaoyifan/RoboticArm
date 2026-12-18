"""Offline checks at a zero-duration cargo ownership change, before integration."""

from dataclasses import dataclass

import numpy as np

from .carryon import SOLID_SHA


@dataclass(frozen=True)
class Snapshot:
    step: int
    held: tuple[str, int] | None
    states: dict


def capture(step, bodies, held=None):
    """Copy live arrays so a later in-place reset cannot rewrite the evidence."""
    states = {}
    names = set()
    arrays = []
    for body in bodies:
        key = body.instance_id, body.generation
        if not key[0] or key[0] in names or body.asset_sha256 != SOLID_SHA:
            raise ValueError(f'invalid carryon identity {key}')
        names.add(key[0])
        state = body.state
        values = []
        for field, width in [('position_m', 3), ('orientation_xyzw', 4),
                             ('linear_m_s', 3), ('angular_rad_s', 3)]:
            value = np.asarray(getattr(state, field))
            if value.dtype.kind != "f" or value.shape != (width,) or not np.isfinite(value).all():
                raise ValueError(f'invalid {key} {field}')
            if any(np.shares_memory(value, other) for other in arrays):
                raise ValueError(f'shared state {key} {field}')
            arrays.append(value)
            if field == 'orientation_xyzw':
                if abs(np.linalg.norm(value.astype(float)) - 1) > 1e-6:
                    raise ValueError(f'non-unit quaternion {key}')
                if value[np.argmax(np.abs(value))] < 0:
                    value = -value
            values.append(tuple(value))
        states[key] = tuple(values)
    if held is not None and held not in states:
        raise ValueError('unknown held cargo')
    return Snapshot(step, held, states)


def verify_switch(before, after, target, event, tcp):
    """Check the same physical instant on either side of a mode switch.

    TCP position and both velocities are world vectors, ordered as in RigidState.
    For a real impulse, record the two sides after that impulse, before integration.
    """
    if before.step != after.step or before.states.keys() != after.states.keys():
        raise ValueError('step or roster changed')
    if target not in before.states:
        raise ValueError('stale target')
    transitions = {'attach': (None, target), 'release': (target, None),
                   'drop': (target, None), 'cancel_held': (target, target)}
    if transitions.get(event) != (before.held, after.held):
        raise ValueError('invalid ownership change')
    for key, state in before.states.items():
        if state != after.states[key]:
            raise ValueError(f'discontinuous state {key}')
    pos, _, linear, angular = before.states[target]
    offset = np.subtract(pos, tcp.position_m, dtype=float)
    v = np.asarray(tcp.linear_m_s, dtype=float)
    w = np.asarray(tcp.angular_rad_s, dtype=float)
    if any(a.shape != (3,) or not np.isfinite(a).all() for a in (v, w, np.asarray(tcp.position_m))):
        raise ValueError('invalid TCP sample')
    expected = v + np.cross(w, offset)
    for actual, required in [(linear, expected), (angular, w)]:
        # Compare at the recorded precision. No time step or drift allowance here.
        if not np.array_equal(actual, required.astype(np.asarray(actual).dtype)):
            raise ValueError('inconsistent rigid velocity')
