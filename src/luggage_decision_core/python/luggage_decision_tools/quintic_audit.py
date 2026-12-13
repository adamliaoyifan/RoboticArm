"""Independent Bernstein form of the controller's quintic Hermite segments."""
import numpy as np


def controls(left, right):
    values = [np.asarray(v, dtype=float) for point in (left, right)
              for v in (point.positions, point.velocities, point.accelerations)]
    if any(v.shape != (6,) or not np.isfinite(v).all() for v in values):
        raise ValueError('UNSUPPORTED_CONTROLLER_INTERPOLATION')
    q0, v0, a0, q1, v1, a1 = values
    time_ns = lambda point: point.time_from_start.sec*10**9+point.time_from_start.nanosec
    h = (time_ns(right)-time_ns(left))*1e-9
    if h <= 0.:
        raise ValueError('KNOT_TIME_ORDER')
    return np.asarray([q0, q0+h*v0/5., q0+2.*h*v0/5.+h*h*a0/20.,
                       q1-2.*h*v1/5.+h*h*a1/20., q1-h*v1/5., q1])


def split(control, fraction=.5):
    level = np.array(control, copy=True)
    left, right = [level[0]], [level[-1]]
    while len(level) > 1:
        level = (1.-fraction)*level[:-1]+fraction*level[1:]
        left.append(level[0])
        right.append(level[-1])
    return np.asarray(left), np.asarray(right[::-1])


def evaluate(control, fraction):
    if not 0. <= fraction <= 1.:
        raise ValueError('SAMPLE_OUTSIDE_KNOT_INTERVAL')
    return split(control, fraction)[0][-1]
