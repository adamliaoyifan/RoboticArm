"""Checks for the offline evaluator. No MCAP, simulator or ROS graph required."""

import numpy as np
import pytest

import evaluate as ev


def test_joint_position_band_includes_reversal_and_rejects_extrapolation():
    q = np.zeros((3, 7))
    q[:, 0] = [1, 1.05, 1.1]
    for amplitude, band in [(0., 'static'), (.006, 'slow'), (.02, 'fast')]:
        q[1, 6] = amplitude
        assert ev.motion(q, 1, 1.1)[0] == band
    with pytest.raises(ValueError, match='JOINT_GAP'):
        ev.motion(q, .99, 1.1)


def test_reference_detects_shift_hidden_by_refitting():
    y, z = np.meshgrid(np.linspace(-2, -1.2, 20), np.linspace(0, 1, 20))
    x = np.column_stack((-np.ones(y.size), y.ravel(), z.ravel()))
    ref = ev.plane(x, 0)
    assert ev.wall(x, 0).all()
    residual = ev.residual(x+[.01, 0, 0], ref)
    assert residual['local'] == pytest.approx(0, abs=1e-9)
    assert residual['fixed'] == pytest.approx(10)
    with pytest.raises(ValueError, match='DEGENERATE'):
        ev.plane(x[:20], 0)


def test_real_frontend_slice_limit_and_source_index(tmp_path, monkeypatch):
    robot = ev.build(tmp_path)
    monkeypatch.syspath_prepend(str(tmp_path))
    import _deskew
    replay = _deskew.Replay(robot.read_text(),
                            (ev.ROOT/'src/elfin_moveit_config/config/S20.srdf').read_text())
    traj = [(t, [.05*(t-10), 0, 0, 0, 0, 0]) for t in np.arange(9.9, 10.25, .01)]
    p = np.zeros(4, dtype=list(ev.LIDAR_SCAN_FIELDS))
    p['timestamp'] = [10e9, 10.1004e9, 10.05e9, 10.01e9]
    p['x'] = 5.
    p['tag'][2] = 1
    with pytest.raises(RuntimeError, match='SLICE_LIMIT_EXCEEDED'):
        replay.scan(traj, 10., p.tobytes(), 0., False)
    slices, moved, buf = replay.scan(traj, 10., p.tobytes(), 0., True)
    assert moved and slices == 4
    rows = np.frombuffer(buf, dtype='d').reshape(-1, 7)
    assert list(rows[:, 0]) == [0, 3, 1]
    np.testing.assert_allclose(rows[:, 1:4], np.tile(rows[0, 1:4], (3, 1)))
    assert np.linalg.norm(rows[-1, 4:]-rows[0, 4:]) > .001
    with pytest.raises(RuntimeError, match='JOINT_GAP'):
        replay.scan(traj[:12], 10., p.tobytes(), 0., True)
