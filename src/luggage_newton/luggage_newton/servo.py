"""Discrete position servo with joint travel, speed and acceleration limits."""
import numpy as np


def stopping_speed(distance, dt, dv):
    """Invert distance = dt * sum(max(speed - i * dv, 0)) for one axis."""
    steps = np.maximum(1., np.ceil(np.sqrt(.25 + 2 * distance / (dv * dt)) - .5))
    return distance / (steps * dt) + .5 * (steps - 1) * dv


class Servo:
    def __init__(self, q, dt, limits, acceleration):
        self.q = np.array(q, dtype=float)
        self.dt = dt
        self.low, self.high, self.speed = limits.T
        self.dv = acceleration * dt - np.spacing(self.speed.astype(np.float32))
        self.velocity = np.zeros(6)
        self.goal = self.q.copy()
        self.remaining = 0
        if (dt not in (.005, .010) or self.dv.shape != (6,) or not np.isfinite(self.dv).all()
                or np.any(self.dv <= 0) or np.any(self.speed <= 0)):
            raise ValueError("invalid joint rates")

    def advance(self, target):
        if target is not None:
            if self.remaining:
                raise ValueError("early controller update")
            goal = np.asarray(target, dtype=float)
            if (goal.shape != (6,) or not np.isfinite(goal).all()
                    or (goal < self.low).any() or (goal > self.high).any()):
                raise ValueError("invalid arm command")
            self.hold = goal == self.goal
            self.goal = goal.copy()
            self.remaining = round(.01 / self.dt)
        if self.remaining:
            error = self.goal - self.q
            desired = error / (self.remaining * self.dt)
            travel = np.where(error > 0, self.high - self.q, self.q - self.low)
            distance = np.where(self.hold, np.abs(error), travel)
            bound = np.minimum(self.speed, stopping_speed(distance, self.dt, self.dv))
            self.velocity = np.clip(np.clip(desired, -bound, bound),
                                    self.velocity - self.dv, self.velocity + self.dv)
            self.q += self.velocity * self.dt
            self.remaining -= 1
        elif np.any(self.velocity):
            raise RuntimeError("missing controller update while moving")
        return self.q, self.velocity
