import numpy as np
import pytest

from luggage_newton.servo import Servo


@pytest.mark.parametrize("dt", [.005, .010])
def test_cancel_rewinds_one_control_tick_without_impulsive_reversal(dt):
    start = np.zeros(6)
    servo = Servo(start, dt, np.tile([-2., 2., 1.57], (6, 1)), np.full(6, 3.14))
    samples = []
    for i in range(1, 101):
        goal = (min(i, 30) * .01) ** 2 * np.ones(6)
        if i > 30:
            goal[:] = .29**2
        for substep in range(round(.01/dt)):
            q, v = servo.advance(goal if substep == 0 else None)
            samples.append((q.copy(), v.copy()))
    q, v = np.array(samples).transpose(1, 0, 2)
    assert np.abs(np.diff(v, axis=0) / dt).max() <= 3.14 + 1e-12
    np.testing.assert_allclose(np.diff(q, axis=0), dt*v[1:], atol=1e-14)
    assert q.max() < .16
    np.testing.assert_allclose(q[-10:], .29**2)
    np.testing.assert_allclose(v[-10:], 0., atol=1e-12)


def test_servo_rejects_target_beyond_axis_travel():
    servo = Servo(np.zeros(6), .005, np.tile([-1., 1., 1.57], (6, 1)), np.full(6, 3.14))
    with pytest.raises(ValueError):
        servo.advance([0.]*5 + [1.01])
