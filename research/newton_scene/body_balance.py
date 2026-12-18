"""Independent world-frame momentum audit using the original two-sided contact rows."""
import numpy as np
from scipy.spatial.transform import Rotation

from .shape_roles import ordered_contacts


def intervals(states, rows, capacity):
    counts = states[:, -1]
    if (not np.isfinite(states).all() or not np.isfinite(rows).all() or counts[-1] != 0
            or np.any(counts < 0) or np.any(counts > capacity)
            or np.any(counts != counts.astype(int)) or counts.sum() != len(rows)):
        raise ValueError('missing or truncated contact rows')
    return np.repeat(np.arange(len(states)-1), counts[:-1].astype(int))


def peak(vectors):
    return float(np.linalg.norm(vectors, axis=-1).max(initial=0.))


def balance(info, states, raw):
    """Use surface anchors for the floor and shared midpoints between free bodies."""
    n = len(info['instances'])
    dt = info['dt']
    mass = info['mass_kg']
    inertia = np.asarray(info['inertia_kg_m2'])
    if 'body_inertias' in info:
        diagonals = np.asarray(info['body_inertias'])
        if diagonals.shape != (n, 3) or not np.all(diagonals > 0):
            raise ValueError('invalid per-body inertia')
        inertia = diagonals[:, None, :]
    t = intervals(states, raw, info['contact_max'])
    rows, swap = ordered_contacts(info, raw)
    q = states[:, :-1].reshape(len(states), n, 13).astype(float)
    c, v, w = q[:, :, :3], q[:, :, 7:10], q[:, :, 10:13]
    if not np.allclose(np.linalg.norm(q[:, :, 3:7], axis=2), 1., atol=1.e-5):
        raise ValueError('bad body rotation')
    rot = Rotation.from_quat(q[:, :, 3:7].reshape(-1, 4)).as_matrix().reshape(-1, n, 3, 3)
    angular = ((rot * inertia) @ rot.swapaxes(-1, -2) @ w[..., None])[..., 0]
    a, b = rows[:, :2].astype(int).T
    both = b < n
    f = rows[:, 13:16].astype(float)
    hit = c[t, a] + np.einsum('ijk,ik->ij', rot[t, a], rows[:, 2:5])
    j, other = t[both], b[both]
    opposite = rows[:, 5:8].astype(float)
    opposite[both] = c[j, other] + np.einsum('ijk,ik->ij', rot[j, other], opposite[both])
    anchor = hit.copy()
    anchor[both] = (hit[both]+opposite[both])*.5
    gravity = np.broadcast_to(np.asarray(info['gravity_m_s2']), (3,))
    net = np.zeros_like(v[:-1])
    torque = np.zeros_like(net)
    ta = np.cross(anchor-c[t, a], f)
    tb = np.cross(anchor[both]-c[j, other], -f[both])
    np.add.at(net, (t, a), f)
    np.add.at(net, (j, other), -f[both])
    np.add.at(torque, (t, a), ta)
    np.add.at(torque, (j, other), tb)
    expected = ta.copy()
    expected[swap] = 0.
    expected[swap & both] = tb[swap[both]]
    external = np.cross(c[:-1], mass*gravity).sum(axis=1)
    np.add.at(external, t[~both], np.cross(hit[~both], f[~both]))
    total_l = (angular + np.cross(c, mass*v)).sum(axis=1)
    linear = net + mass*gravity - mass*np.diff(v, axis=0)/dt
    spin = torque - np.diff(angular, axis=0)/dt
    metrics = dict(linear_N=peak(linear), angular_Nm=peak(spin),
                   torque_export_Nm=peak(expected-raw[:, 16:19]),
                   system_Nm=peak(external-np.diff(total_l, axis=0)/dt))
    if not np.isfinite(list(metrics.values())).all():
        raise ValueError('nonfinite residual')
    return dict(passed=max(metrics.values()) <= .001, **metrics)
