"""P0 R03, carry_lidar_0. Exercise the real spline and FCL on the two intersecting faces."""
from hashlib import sha256
import json
from pathlib import Path
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_newton.uld_guard import JOINTS, MeshDistances, UldGuard
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg
from luggage_planning.joint_operation.exploration_clearance import CLEARANCE_M, ClearanceRefused
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.motion.offline_ik import Urdf
from luggage_planning.placement_prior.contracts import Snapshot, Transform
from luggage_planning.trajectory_postprocess.operation import leg_message


# 01106_observation_motion_goal, first complete rest-to-rest interval.
START = (-1.2872390747070312, -2.658015727996826, -0.3942919075489044,
         4.624858856201172, 1.5768250226974487, -1.2872381210327148)
END = (-1.7655558988037803, -2.594346201066096, 0.022845293113879617,
       0.1815344032787296, -0.7587197068554361, -0.0631122425100612)
LINK = 'mid360_mount_frame'
# N02 world_mesh at the first zero gap, in world and mount coordinates respectively.
RIM = np.array([
    [-0.9236427545547485, -1.0136638879776, 2.0811095237731934],
    [-0.9230183362960815, 0.9963391423225403, 2.079862356185913],
    [-0.923003613948822, -1.0136638879776, 2.079854965209961],
])
MOUNT = np.array([
    [0.03249996072822081, -0.0325000162858482, 0.059999989257375985],
    [0.032499963323880054, 0.03249994784196808, 0.05999998490040681],
    [-0.032500046169446906, -0.03250001610010034, 0.059999984084705915],
])


def witness_guard():
    """One pair, independent of the external N02 release. Keep real FK and distance queries."""
    share = Path(get_package_share_directory('luggage_description'))
    config = share / 'config/scene_tf_deploy_update.yaml'
    xml, _ = expand_and_patch(share / 'urdf/elfin_s20_with_camera.urdf.xacro', config_path=config)
    xyz, rpy = world_transform(load_scene_tf_config(config), 'container_link')
    guard = object.__new__(UldGuard)
    guard.arm = Urdf(xml)
    guard.frame = np.eye(4)
    guard.frame[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    guard.frame[:3, 3] = xyz
    guard.model_sha256 = sha256(xml.encode()).hexdigest()
    guard.asset_sha256 = sha256(RIM.tobytes() + MOUNT.tobytes()).hexdigest()
    path = guard.arm.path_to(LINK)
    guard.paths = {LINK: path}
    guard.mesh = MeshDistances({'uld': RIM, LINK: MOUNT}, [('uld', LINK)])
    guard.half = np.array(guard.mesh.half[1:])
    guard.parts = [guard.mesh.objects['uld']]
    guard.centres = guard.mesh.centre[:1]
    guard.extents = np.array(guard.mesh.half[:1])
    # The full chain length bounds displacement per radian for every joint.
    length = sum(np.linalg.norm(guard.arm.joints[j]['xyz']) for j in path)
    guard.radii = np.full((1, 6), length + np.linalg.norm(MOUNT, axis=1).max())
    snapshot = Snapshot('r03', 5323, 'rim', guard.model_sha256, Transform.from_matrix(guard.frame),
                        b'r03', RIM.tobytes())
    return guard, snapshot


@pytest.fixture
def leg():
    knots = (JointKnot(START, (0.,) * 6, (0.,) * 6, (), 0),
             JointKnot(END, (0.,) * 6, (0.,) * 6, (), 26532616817))
    return OperationLeg('post_place_explore', 'retreat', 'carry_lidar_0', 'r03',
                        500670000000, tuple(JOINTS), knots)


def test_r03_reject_first_contact_and_accept_j2_neighbor(leg):
    guard, snapshot = witness_guard()
    trajectory = leg_message(leg)
    records = []

    def record(name, raw):
        records.append(json.loads(raw))

    def prove():
        return guard.prove(trajectory, snapshot, deadline=time.monotonic() + 10.,
                           cancelled=lambda: False, record=record)

    assert CLEARANCE_M == .002
    assert not guard.check(trajectory, 'post_place_explore', record)
    hit = records[-1]['closest']
    assert hit['pair'] == ['uld', LINK] and hit['gap_m'] == 0. and hit['sample'] == 2555
    with pytest.raises(ClearanceRefused):
        prove()
    assert records[-1]['link'] == LINK and records[-1]['minimum_m'] == 0.
    assert records[-1]['q'] == list(END)

    trajectory.points[1].positions[1] -= .02
    assert guard.check(trajectory, 'post_place_explore', record)
    assert records[-1]['closest']['gap_m'] > CLEARANCE_M
    proof = prove()
    assert guard.verify(proof, trajectory, snapshot)
    assert proof.lower_bound_m > CLEARANCE_M


def test_r03_explorer_refuses_before_native_certification_or_dispatch(leg):
    guard, snapshot = witness_guard()
    refusals = []
    explorer = object.__new__(PostPlaceExplorer)
    explorer.ports = SimpleNamespace(snapshot=snapshot, deadline=time.monotonic() + 10.,
                                     cancelled=lambda: False)
    explorer.refresh_attempts = 1
    explorer.motion = SimpleNamespace(exploration_guard=guard)
    explorer.record = lambda name, raw: refusals.append((name, json.loads(raw)))
    explorer.certify = lambda *_: pytest.fail('ULD refusal must precede native certification')
    assert not explorer.move(leg)
    assert refusals[-1] == ('explore_candidate_refused.json', dict(
        request_id='carry_lidar_0', reason='EXPLORATION_CLEARANCE_REFUSED', minimum_m=0.))
