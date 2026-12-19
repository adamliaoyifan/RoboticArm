"""Two pre-truth controller windows, sampled at the actual rejection boundary."""
import json
from pathlib import Path

import numpy as np
import pytest
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from luggage_newton.uld_guard import JOINTS, MeshDistances, UldGuard, model_inputs, surfaces


ASSETS = Path.home()/'.local/share/elfin-assets/newton/a5-492adf93-v1'
XYZ = [-1.659, -.044, .001]
RPY = [0, 0, -3.1415853071795863]
pytestmark = pytest.mark.skipif(not ASSETS.is_dir(), reason='requires verified world assets')


def path(*rows):
    return JointTrajectory(joint_names=JOINTS, points=[
        JointTrajectoryPoint(positions=q, velocities=[0.]*6, accelerations=[0.]*6,
                             time_from_start=Duration(nanosec=10000000*i))
        for i, q in enumerate(rows)])


@pytest.mark.parametrize('run,planning_mm', [('mj1', 1.298083), ('isaac1', 1.648501)])
def test_window(run, planning_mm):
    fixture = json.loads(Path(__file__).with_name('uld_windows.json').read_bytes())[run]
    guard = UldGuard(ASSETS, XYZ, RPY)
    link = fixture['link']
    root, report = model_inputs(ASSETS)
    geometry = dict(surfaces(root, report))
    assert len(geometry['uld']) == 3*130260
    file = Path(__file__).parents[2]/'luggage_gazebo/models/airport_container_real/meshes/container_collision.stl'
    v = np.ndarray((8000, 3, 3), dtype='<f4', buffer=file.read_bytes(), offset=96,
                   strides=(50, 12, 4)).reshape(-1, 3)
    t = np.asarray(report['frames']['container_link'])
    coarse = MeshDistances({'uld': v@t[:3, :3].T+t[:3, 3], link: geometry[link]}, [('uld', link)])
    records = []
    def save(name, data):
        records.append(json.loads(data))
    before = fixture['before']
    assert guard.check(path(before, before), run, save)
    for source in ('q', 'target'):
        q = fixture[source]
        gap = coarse.closest({link: guard.arm.tcp(q, guard.paths[link])})['gap_m']
        assert gap*1000 == pytest.approx(planning_mm, abs=.002)
        assert not guard.check(path(before, q, before), run, save)
        assert records[-1]['closest']['sample'] == 1
        assert records[-1]['closest']['pair'] == ['uld', link]


def test_wrong_transform_or_missing_mesh(tmp_path):
    with pytest.raises(ValueError, match='ULD_FRAME_MISMATCH'):
        UldGuard(ASSETS, [0, 0, 0], RPY)
    with pytest.raises((ValueError, FileNotFoundError)):
        UldGuard(tmp_path, XYZ, RPY)
