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


@pytest.fixture(scope='module')
def exploration():
    from luggage_planning.placement_prior.contracts import Snapshot, Transform
    guard = UldGuard(ASSETS, XYZ, RPY)
    snapshot = Snapshot('scene', 1, 'geometry', guard.model_sha256, Transform.from_matrix(guard.frame),
                        b'surface', b'pinned-scene')
    return guard, snapshot


# R03, measured at 530.38 s. Back off J2 by .05 rad to get clear end knots.
R03 = [-1.7653193473815918, -2.5943777561187744, 0.022638952359557152,
       0.1837323158979416, -0.7575643062591553, -0.06371776014566422]


def clear_endpoints():
    q = R03.copy()
    q[1] -= .05
    trajectory = path(q, q)
    trajectory.points[-1].time_from_start = Duration(sec=1)
    return trajectory


def test_real_mesh_contact_between_identical_clear_knots(exploration):
    from luggage_newton.uld_guard import ClearanceRefused
    import time
    guard, snapshot = exploration
    trajectory = clear_endpoints()
    # Opposite endpoint velocities give a +5/16 * .16 rad midpoint excursion.
    trajectory.points[0].velocities[1] = .16
    trajectory.points[1].velocities[1] = -.16
    records = []
    with pytest.raises(ClearanceRefused):
        guard.prove(trajectory, snapshot, deadline=time.monotonic()+5., cancelled=lambda:False,
                    record=lambda name, data: records.append(json.loads(data)))
    hit, = records
    assert hit['checked'] == 2 and hit['minimum_m'] == 0.
    assert hit['link'] == 'mid360_mount_frame'
    assert hit['q'] == pytest.approx(R03)


def test_proof_bound_to_exact_curve_model_scene_and_asset(exploration):
    from dataclasses import replace
    import time
    guard, snapshot = exploration
    trajectory = clear_endpoints()
    proof = guard.prove(trajectory, snapshot, deadline=time.monotonic()+5., cancelled=lambda:False,
                        record=lambda *_: None)
    assert guard.verify(proof, trajectory, snapshot)
    assert len(proof.links) == 10 and proof.lower_bound_m > .002
    for invalid in (None, replace(proof, expires=0.), replace(proof, links=proof.links[1:]),
                    replace(proof, intervals=0), replace(proof, lower_bound_m=.002),
                    replace(proof, binding=replace(proof.binding, asset_sha256='wrong')),
                    replace(proof, binding=replace(proof.binding, clearance_m=0.))):
        with pytest.raises(ValueError):
            guard.verify(invalid, trajectory, snapshot)
    for altered in (replace(snapshot, scene_cdr=b'changed'), replace(snapshot, model_hash='other'),
                    replace(snapshot, scene_revision='other'),
                    replace(snapshot, world_from_container=replace(
                        snapshot.world_from_container, translation=(0., 0., 0.)))):
        with pytest.raises(ValueError):
            guard.verify(proof, trajectory, altered)
    trajectory.points[-1].time_from_start.nanosec += 1
    with pytest.raises(ValueError):
        guard.verify(proof, trajectory, snapshot)
    with pytest.raises(TimeoutError, match='DEADLINE'):
        guard.prove(trajectory, snapshot, deadline=time.monotonic()-1., cancelled=lambda:False,
                    record=lambda *_: None)
