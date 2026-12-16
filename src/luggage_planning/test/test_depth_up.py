"""WHD/HWD from observed proposals through bound geometry and release checks."""
import math
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import placement_rotation
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.orientations import placement_orientation
from luggage_planning.joint_operation.placement_frontier import bound_frontier, is_floor_placement
from luggage_planning.joint_operation.position_batches import placement_position_key
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.priority_placement import PriorityRanking
from luggage_planning.joint_operation.proposal_support import ProposalSupport
from luggage_planning.joint_operation.release_coverage import release_coverage
from luggage_planning.joint_operation.search_configuration import SearchConfiguration
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from luggage_planning.placement_prior.requests import admit_placement_targets
from test_joint_operation_observer import configuration, snapshot
from test_placement_frontier import fixture, geometry

FOUR = ('wdh', 'dwh', 'whd', 'hwd')
BOX = (.28, .20, .08)
FLOOR = .53


def observe(tmp_path, size):
    cfg, _, _ = configuration(tmp_path, size=size, floor=FLOOR, resolution=.02)
    return snapshot(cfg, [1]*math.prod(cfg.dimensions_xyz))


def proposals(captured, allowed, mode=''):
    config = SearchConfiguration(mode='canonical', allowed_orientation_ids=allowed)
    owner = SimpleNamespace(limits=load_attachment_geometry_policy(), margin=.01,
        vertical_margin=0., slot_limit=32, allowed_orientation_ids=config.allowed_orientation_ids,
        _record=lambda *args: None)
    request = SimpleNamespace(placement_task_mode=mode, slots=[], candidate_limit=8,
        detection=SimpleNamespace(width=BOX[0], depth=BOX[1], height=BOX[2]))
    return JointOperationPrepareNode._placements(owner, request, captured.surface, captured.volume)


@pytest.mark.parametrize('mode', ['', 'floor'])
def test_four_poses_are_generated_and_admitted_on_same_observation(tmp_path, mode):
    captured = observe(tmp_path, (.44, .44, .50))
    pool = proposals(captured, FOUR, mode)
    assert len({row.slot_id for row in pool}) == len(pool)
    poses = [row.container_from_box for row in pool]
    expected = dict(wdh=BOX, dwh=(.20,.28,.08), whd=(.28,.08,.20), hwd=(.08,.28,.20))
    directed = set()
    for pose in poses:
        matrix = Rotation.from_quat(pose.quaternion_xyzw).as_matrix()
        name = placement_orientation(pose).value
        assert abs(matrix) @ BOX == pytest.approx(expected[name])
        assert pose.translation[2] == pytest.approx(FLOOR + expected[name][2]/2)
        directed.add((name, tuple(np.rint(matrix[:, 0]))))
    assert len(directed) == 8
    assert all(admit_placement_targets(captured.surface, BOX, poses, volume=captured.volume))
    for name in FOUR:
        restricted = proposals(captured, (name,), mode)
        assert {placement_orientation(row.container_from_box).value for row in restricted} == {name}


@pytest.mark.parametrize('width,depth,only', [(.40,.16,'whd'), (.16,.40,'hwd')])
def test_only_the_side_fits_a_narrow_gap(tmp_path, width, depth, only):
    captured = observe(tmp_path, (width, depth, .40))
    assert not proposals(captured, ('wdh','dwh'))
    pool = proposals(captured, FOUR)
    assert {placement_orientation(row.container_from_box).value for row in pool} == {only}


def test_side_candidates_use_the_observed_stack_height(tmp_path):
    cfg, _, _ = configuration(tmp_path, size=(.44,.44,.50), floor=FLOOR, resolution=.02)
    nx, ny, nz = cfg.dimensions_xyz
    # Five occupied voxel layers support the box 10 cm above the floor.
    captured = snapshot(cfg, [2]*(nx*ny*5) + [1]*(nx*ny*(nz-5)))
    allowed = ('whd','hwd')
    poses = [row.container_from_box for row in proposals(captured, allowed, 'stack')]
    assert {placement_orientation(pose).value for pose in poses} == set(allowed)
    assert all(pose.translation[2] == pytest.approx(FLOOR+.10+BOX[1]/2) for pose in poses)
    assert all(admit_placement_targets(captured.surface, BOX, poses, volume=captured.volume))
    with pytest.raises(ValueError, match='NO_OBSERVED_FLOOR_PLACEMENT'):
        proposals(captured, allowed, 'floor')


def test_low_ceiling_excludes_side_candidates(tmp_path):
    pool = proposals(observe(tmp_path, (.44, .44, .16)), FOUR)
    assert {placement_orientation(row.container_from_box).value for row in pool} == {'wdh','dwh'}


@pytest.mark.parametrize('turn,name', [(0,'whd'), (1,'hwd'), (2,'whd'), (3,'hwd')])
def test_frontier_rebinding_ranking_and_conservative_release(turn, name):
    surface, admission = fixture()
    box = geometry(offset=.015)
    dims = box.measured_dimensions_wdh
    q = Rotation.from_euler('xz', [90, 90*turn], degrees=True).as_quat()
    pose = Transform((0., 0., FLOOR+dims[1]/2), tuple(q))
    other = Transform(pose.translation, tuple(-q))
    row = PlacementCandidate(name, pose)
    assert placement_position_key(pose) == placement_position_key(other)
    assert placement_position_key(pose)[1] == name
    assert is_floor_placement(row, dims, surface)
    bound = admission.check(box, pose)
    assert bound['accepted'], bound
    expected, _ = box.conservative_pose_at_box((0.,0.,pose.translation[2]+admission.release_gap_m),tuple(q))
    assert bound['release_conservative_center_container'] == pytest.approx(expected)
    rank = PriorityRanking(dims, surface)
    rank.allowed_orientation_ids = FOUR
    assert rank.priority_prefix(row)[0] is False
    assert rank.evaluate(row, box, admission)[0][-1] == pytest.approx(0.)
    extra = bound_frontier((row,), box, admission)
    assert extra.new_placements
    assert all(placement_orientation(p.container_from_box).value == name for p in extra.new_placements)
    surface['height'][:] = .10
    surface['state'][:] = 'occupied'
    raised = ProposalSupport(surface, dims).rebind(pose)
    assert raised.translation[2] == pytest.approx(FLOOR+.10+dims[1]/2)
    assert not is_floor_placement(PlacementCandidate('stack', raised), dims, surface)


@pytest.mark.parametrize('turn', [0, 1])
def test_only_the_upward_depth_face_counts_for_release(turn):
    q = Rotation.from_euler('xz', [90, 90*turn], degrees=True).as_quat()
    center = (0.,0.,FLOOR+BOX[1]/2)
    surface = dict(resolution_m=.02, origin_xy_container=(-.2,-.2),
        state=np.full((20,20), 'occupied'), surface_z_container=np.full((20,20), FLOOR+BOX[1]))
    target = Transform(center, tuple(q))
    good = release_coverage(surface, target, BOX)
    assert good['accepted'] and good['expected_columns'] == 14*4
    surface['surface_z_container'][:] = center[2]+BOX[2]/2
    assert not release_coverage(surface, target, BOX)['accepted']


def test_no_arbitrary_tilt_or_width_up_or_legacy_ranker():
    for angle in (1., 89., 91., 180.):
        with pytest.raises(ValueError):
            placement_rotation(Rotation.from_euler('x', angle, degrees=True).as_quat())
    with pytest.raises(ValueError):
        placement_rotation(Rotation.from_euler('y', 90, degrees=True).as_quat())
    with pytest.raises(ValueError, match='NATIVE_POSITION_RANKER'):
        SearchConfiguration(mode='canonical', allowed_orientation_ids=FOUR, ranker_identity=('learned',))


@pytest.mark.parametrize('turn', range(4))
def test_side_target_keeps_both_directed_pick_proposals(turn):
    from test_joint_operation_candidates import request_and_context, propose_contact
    _, context = request_and_context()
    q = Rotation.from_euler('xz', [90, 90*turn], degrees=True).as_quat()
    target = Transform((.8, -.8, .85), tuple(q))
    contacts = [propose_contact(context.domain, context._model, query_id='hint',
        world_from_place_box=target, desired_world_from_tool=Transform((0.,-.8,1.), hint),
        max_center_checks=64) for hint in ((1.,0.,0.,0.), (0.,1.,0.,0.))]
    assert all(row.reason == 'OBSERVED_FOOTPRINT_PROPOSAL' and row.checked_centres > 0
               for row in contacts)
    assert math.cos(contacts[0].yaw_rad - contacts[1].yaw_rad) == pytest.approx(-1.)


def test_hardware_launch_passes_explicit_subset_without_starting_nodes(tmp_path, monkeypatch):
    from test_hardware_packing_launch import context, launch_module
    from luggage_planning.deploy import hardware_packing_launch
    ctx = context(tmp_path)
    ctx.launch_configurations['operation_search_allowed_orientations'] = 'whd,hwd'
    monkeypatch.setattr(hardware_packing_launch, 'Node', lambda **kwargs: kwargs)
    nodes = launch_module()._frame_nodes(ctx)
    prepare = next(n for n in nodes if n['name'] == 'joint_operation_prepare')
    assert prepare['parameters'][-1]['search_allowed_orientations'] == ['whd','hwd']
