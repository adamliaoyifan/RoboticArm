"""Exact sampled guard witnesses and separate continuous exploration proofs."""
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from luggage_newton.uld_guard import JOINTS, MeshDistances, UldGuard, model_inputs, samples, surfaces


ASSETS = Path.home()/'.local/share/elfin-assets/newton/a5-492adf93-v1'
XYZ = [-1.659, -.044, .001]
RPY = [0, 0, -3.1415853071795863]
pytestmark = pytest.mark.skipif(not ASSETS.is_dir(), reason='requires verified world assets')


def test_renderer_calibration_matches_both_publishers():
    from luggage_newton import camera, lidar
    from luggage_newton.operation import scene_robot
    root, _ = model_inputs(ASSETS)
    scene = ET.parse(root / 'fk/scene.urdf')
    rgbd, = scene.findall(".//sensor[@name='d435']")
    assert rgbd.findtext('gz_frame_id') == camera.FRAME == 'camera_depth_optical_frame'
    assert int(rgbd.findtext('camera/image/width')) == camera.WIDTH == 640
    assert int(rgbd.findtext('camera/image/height')) == camera.HEIGHT == 360
    assert float(rgbd.findtext('camera/horizontal_fov')) == 1.56005
    assert float(rgbd.findtext('camera/clip/near')) == .26
    assert float(rgbd.findtext('camera/clip/far')) == 3.
    for dt in (5_000_000, 10_000_000):
        count = sum(camera.exposure(t, dt) for t in range(dt, 1_000_000_001, dt))
        assert count == float(rgbd.findtext('update_rate')) == 15
    scan, = scene.findall(".//sensor[@name='mid360s']")
    assert scan.findtext('gz_frame_id') == lidar.FRAME_ID == 'livox_frame'
    assert float(scan.findtext('update_rate')) == 1e9 / lidar.PERIOD_NS == 10
    assert int(scan.findtext('lidar/scan/horizontal/samples')) == lidar.H_SAMPLES == 720
    assert int(scan.findtext('lidar/scan/vertical/samples')) == lidar.V_SAMPLES == 128
    assert float(scan.findtext('lidar/scan/vertical/min_angle')) == lidar.V_MIN == -.12217305
    assert float(scan.findtext('lidar/scan/vertical/max_angle')) == lidar.V_MAX == .90757121
    assert float(scan.findtext('lidar/range/min')) == .1
    assert float(scan.findtext('lidar/range/max')) == 40
    robot = scene_robot(root)
    assert robot.floor_error_m == robot.self_mask_padding_m == .005
    xml = ET.fromstring(robot.urdf)
    assert xml.find('.//gazebo') is xml.find('.//sensor') is xml.find('ros2_control') is None
    for name in ('suction_panel', 'eef_mount_adapter', 'mid360_mount_frame', 'camera_link'):
        link = f"link[@name='{name}']"
        assert len(xml.findall(link + '/collision')) == len(scene.findall(link + '/collision')) > 0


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
    file = Path(__file__).parents[2]/'luggage_description/meshes/airport_container_real/container_collision.stl'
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


def test_guard_model_identity_and_controller_geometry(exploration):
    from hashlib import sha256
    import xml.etree.ElementTree as ET
    from luggage_newton.control import description
    from luggage_newton.operation import scene_robot, semantic_for

    guard, _ = exploration
    robot = scene_robot(ASSETS)
    assert robot.floor_error_m == robot.self_mask_padding_m == .005
    assert guard.model_sha256 == sha256((robot.urdf + semantic_for(robot.urdf)).encode()).hexdigest()
    scene = ET.fromstring(robot.urdf)
    controller = ET.fromstring(description(ASSETS))
    assert scene.find('ros2_control') is None
    assert scene.find('gazebo') is controller.find('gazebo') is None
    assert controller.findtext('ros2_control/hardware/plugin') == 'luggage_newton/Arm'
    for model, path in ((scene, 'fk/scene.urdf'), (controller, 's20.urdf')):
        original = ET.parse(ASSETS/path)
        for tag in ('material', 'link', 'joint'):
            assert [ET.tostring(e) for e in model.findall(tag)] == [
                ET.tostring(e) for e in original.findall(tag)]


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


def checked(guard, trajectory, name='test'):
    records = []
    passed = guard.check(trajectory, name, lambda key, raw: records.append((key, json.loads(raw))))
    (key, result), = records
    assert key == 'uld_path.json' and result['name'] == name and result['passed'] is passed
    return result


@pytest.mark.parametrize('first,second', [(0, 2), (1, 2), (2, 3)])
def test_first_collision_before_or_at_seed(exploration, first, second):
    guard, _ = exploration
    fixture = json.loads(Path(__file__).with_name('uld_windows.json').read_bytes())['mj1']
    # The 96 controller samples include seed 3 (knot 2) and skip 1 and 2.
    rows = [fixture['before']]*49
    rows[first], rows[second] = fixture['q'], fixture['target']
    result = checked(guard, path(*rows))
    expected = max(0, first*2-1)
    hit = result['closest']
    assert not result['passed'] and result['samples'] == expected+1
    assert hit['sample'] == expected and hit['q'] == fixture['q']
    assert hit['gap_m'] == 0. and hit['points'][0] == hit['points'][1]


@pytest.mark.parametrize('run', ['isaac1', 'mj1'])
def test_near_contact_repeated_minimum_matches_unsplit_mesh(exploration, run):
    guard, _ = exploration
    fixture = json.loads(Path(__file__).with_name('uld_windows.json').read_bytes())[run]
    start = fixture['before']
    near = (.25*np.array(start) + .75*np.array(fixture['q'])).tolist()
    trajectory = path(start, near, start, near)
    expected = None
    for i, q in enumerate(samples(trajectory)):
        poses = {link: guard.arm.tcp(q, joints) for link, joints in guard.paths.items()}
        hit = guard.mesh.closest(poses, path_minimum=expected)
        if expected is None or hit['gap_m'] < expected['gap_m']:
            expected = dict(hit, sample=i, q=list(q))
    assert expected['sample'] == 1 and 0 < expected['gap_m'] < .0002
    result = checked(guard, trajectory)
    assert result['passed'] and result['samples'] == 6 and result['closest'] == expected


@pytest.mark.parametrize('previous', ['camera_link', 'suction_panel'])
def test_simultaneous_link_contacts_respect_previous_winner(exploration, previous, monkeypatch):
    guard, _ = exploration
    q = [-.41497630312249134, -2.6152235405285076, -1.3249012613595328,
         -.6554384739271129, .035227315323479225, 1.5344333526600291]
    monkeypatch.setattr(guard.mesh, 'winner', list(guard.paths).index(previous))
    result = checked(guard, path(q, q))
    assert not result['passed'] and result['samples'] == 1
    assert result['closest']['pair'] == ['uld', previous]


@pytest.mark.parametrize('invalid', ['distance', 'point', 'empty', 'sample'])
def test_invalid_guard_evidence_fails_closed(exploration, monkeypatch, invalid):
    import newton_distance
    from luggage_newton import uld_guard
    guard, _ = exploration
    nan = float('nan')
    if invalid == 'sample':
        monkeypatch.setattr(uld_guard, 'samples', lambda _: [(nan,)*6, (0.,)*6])
    else:
        gap = nan if invalid == 'distance' else .01
        point = [0.]*3 if invalid == 'empty' else [nan]*3
        monkeypatch.setattr(newton_distance, 'distance', lambda *_: (gap, point, [0.]*3))
    with pytest.raises(ValueError, match='INVALID_ULD_'):
        guard.check(clear_endpoints(), 'invalid', lambda *_: pytest.fail('published invalid evidence'))


def test_cap_without_witness_is_only_a_lower_bound(exploration, monkeypatch):
    import newton_distance
    guard, _ = exploration
    q = clear_endpoints().points[0].positions
    geometry = guard._geometry(q, np.arange(10))
    cap_only = []

    def capped(*args):
        cap_only.append(args[-1])
        return args[-1], [0.]*3, [0.]*3

    monkeypatch.setattr(newton_distance, 'distance', capped)
    _, best, winners = guard._distances(geometry, .5)
    assert cap_only and best == .5 and not winners


@pytest.mark.skipif(not os.environ.get('WAVE0_EVIDENCE_ROOT'), reason='requires frozen Wave 0 CDRs')
@pytest.mark.parametrize('run,source,oracle', [
    ('R04', '0363', '0365'), ('R01', '0367', '0369'),
    ('R03', '0593', '0595'), ('R08', '0248', '0250'),
    ('R09', '0285', '0283'), ('R04', '0285', '0284'),
])
def test_wave0_unsplit_mesh_oracle(exploration, run, source, oracle):
    from luggage_msgs.action import ExecuteJointOperationV2
    from moveit_msgs.action import MoveGroup
    from rclpy.serialization import deserialize_message

    driver = Path(os.environ['WAVE0_EVIDENCE_ROOT'])/run/'world/operation/driver'
    expected = json.loads((driver/f'{oracle}_uld_path.json.cdr').read_bytes())
    name = expected['name']
    if name.startswith('observe_'):
        raw = (driver/f'{source}_{name}_result.cdr').read_bytes()
        response = deserialize_message(raw, MoveGroup.Impl.GetResultService.Response)
        trajectory = response.result.planned_trajectory.joint_trajectory
    else:
        raw = (driver/f'{source}_execute_goal.cdr').read_bytes()
        goal = deserialize_message(raw, ExecuteJointOperationV2.Goal)
        trajectory, = (leg.trajectory.trajectory for leg in goal.plan.legs if leg.name == name)
    guard, _ = exploration
    actual = checked(guard, trajectory, name)
    print(run, oracle, name, 'seconds', expected.pop('elapsed_s'), '->', actual.pop('elapsed_s'))
    assert actual == expected
