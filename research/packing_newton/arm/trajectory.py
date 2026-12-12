"""Piecewise arm trajectories with original knots and 240 Hz samples."""

from dataclasses import dataclass

import numpy as np

from .kinematics import S20


@dataclass(frozen=True)
class Sample:
    t_s: float
    phase: str
    leg: str
    joints: np.ndarray
    knot: int | None


def _interval(start, end, dt, u):
    q0, q1 = [np.asarray(k["positions"], dtype=float) for k in (start, end)]
    if not start.get("velocities") and not end.get("velocities"):
        return q0 + u * (q1 - q0)
    v0, v1 = [np.asarray(k["velocities"], dtype=float) * dt for k in (start, end)]
    if not start.get("accelerations") and not end.get("accelerations"):
        return ((1-3*u**2+2*u**3)*q0 + (3*u**2-2*u**3)*q1
                + (u-2*u**2+u**3)*v0 + (u**3-u**2)*v1)
    a0, a1 = [np.asarray(k["accelerations"], dtype=float) * dt**2 for k in (start, end)]
    return (q0 + u*v0 + u**2*a0/2
            + u**3*(10*(q1-q0)-6*v0-4*v1-1.5*a0+.5*a1)
            + u**4*(15*(q0-q1)+8*v0+7*v1+1.5*a0-a1)
            + u**5*(6*(q1-q0)-3*v0-3*v1-.5*a0+.5*a1))


def samples(legs):
    phases = [leg["phase"] for leg in legs]
    if [p for i, p in enumerate(phases) if i == 0 or phases[i-1] != p] != ["pick", "carry", "retreat"]:
        raise ValueError("incomplete phase sequence")
    offset_ns = 0
    last = None
    for leg in legs:
        knots = leg["knots"]
        if tuple(leg["joint_names"]) != S20.joint_names or len(knots) < 2:
            raise ValueError("invalid joint trajectory")
        times = [k["time_from_start_ns"] for k in knots]
        if times[0] != 0 or any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError("non-monotonic knot time")
        if last is not None and not np.allclose(last, knots[0]["positions"], atol=1e-8, rtol=0):
            raise ValueError("discontinuous legs")
        grid = np.arange(0, times[-1], 1e9/240)
        indices = {t: i for i, t in enumerate(times)}
        for t in np.union1d(times, grid):
            i = int(np.searchsorted(times, t, side="right"))-1
            if t in indices:
                joints = np.asarray(knots[i]["positions"], dtype=float)
            else:
                dt = times[i+1]-times[i]
                joints = _interval(knots[i], knots[i+1], dt * 1e-9, (t-times[i])/dt)
            yield Sample(float((offset_ns + t) * 1e-9), leg["phase"], leg["name"], joints, indices.get(t))
        offset_ns += times[-1]
        last = knots[-1]["positions"]
