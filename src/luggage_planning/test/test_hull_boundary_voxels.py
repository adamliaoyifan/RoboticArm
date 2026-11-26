"""Independent corner oracle for a ranking hint; no occupancy mutation."""
from itertools import product
import numpy as np
import pytest
from luggage_description.container_geometry import normalize_descriptor, contains_point, y_max_at_z, EPS
from luggage_planning.joint_operation.hull_boundary_voxels import HullBoundaryVoxels
from luggage_planning.joint_operation.certified_layout import CertifiedLayoutSelection


def hull(chamfer=False):
    fields = dict(length=1., width=1., floor_z=.53, ceiling_z=1.53)
    if chamfer:
        fields['chamfer'] = dict(side='positive_y', floor_y=.25, wall_y=.5, wall_z=1.03)
    return normalize_descriptor(fields)


@pytest.mark.parametrize('chamfer', [False, True])
@pytest.mark.parametrize('phase', [0., .03])
def test_boundary_cache_matches_independent_scalar_corner_oracle(chamfer, phase):
    geometry = hull(chamfer)
    origin = np.array([-.5+phase, -.5+phase, .53+phase])
    before = origin.copy()
    cache = HullBoundaryVoxels(geometry, origin, .1, (10, 10, 10))
    expected = []
    for key in product(range(10), repeat=3):
        centre = origin + (np.array(key)+.5)*.1
        if not contains_point(geometry, centre): continue
        corners = [centre + np.array(sign)*.05 for sign in product((-1, 1), repeat=3)]
        # Scalar face oracle excludes -X only; active centres still lie inside hull.
        if any(x > .5+EPS or y < -.5-EPS or y > y_max_at_z(geometry, z)+EPS or
               z < .53-EPS or z > 1.53+EPS for x, y, z in corners):
            expected.append(tuple(np.round(centre, 12)))
    assert sorted(map(tuple, np.round(cache.centres, 12))) == sorted(expected)
    np.testing.assert_array_equal(origin, before)


def test_open_door_has_no_fixed_wall_penalty_but_deep_wall_does():
    # A non-dividing grid crosses both X boundaries, not the other faces.
    cache = HullBoundaryVoxels(hull(), [-.55, -.24, .79], .12, (9, 4, 4))
    identity = np.eye(3)
    assert cache.overlap_count([-.48, 0., 1.03], [.1]*3, identity, [0.]*3) == 0
    assert cache.overlap_count([.48, 0., 1.03], [.1]*3, identity, [0.]*3) > 0
    assert cache.overlap_count([0., 0., 1.03], [.1]*3, identity, [0.]*3) == 0


def test_rotated_payload_existing_margin_and_empty_boundary_set():
    cache = HullBoundaryVoxels(hull(), [-.55, -.24, .79], .12, (9, 4, 4))
    identity = np.eye(3)
    yaw = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    center, size = [.30, 0., 1.03], [.1, .4, .1]
    assert cache.overlap_count(center, size, identity, [0.]*3) == 0
    assert cache.overlap_count(center, size, yaw, [0.]*3) > 0
    assert cache.overlap_count(center, size, identity, [.11, 0., 0.]) > 0
    empty = HullBoundaryVoxels(hull(), [-.2, -.2, .83], .1, (4, 4, 4))
    assert empty.centres.shape == (0, 3)
    assert empty.overlap_count(center, size, identity, [0.]*3) == 0


def test_boundary_preference_precedes_space_only_within_certified_layer_window():
    owner = CertifiedLayoutSelection()
    def offer(name, region, risk, space, upper=False):
        return owner.retain((upper, 0., region, risk, space, 100., name), name)[1]
    assert offer('deep-wall', 0, 20, -100) == 'deep-wall'
    assert offer('adjacent-clear', 1, 0, -10) == 'adjacent-clear'
    assert offer('door-more-space', 2, 0, -1000) == 'adjacent-clear'
    assert offer('upper-more-space', 0, 0, -1000, True) == 'adjacent-clear'
    assert offer('same-risk-more-space', 0, 0, -20) == 'same-risk-more-space'


def test_preparation_scores_actual_bound_release_geometry(monkeypatch):
    from dataclasses import replace
    from types import SimpleNamespace as NS
    from luggage_msgs.srv import PrepareJointOperationV2
    from luggage_packing.attachment_geometry_adapter import placement_geometry
    from luggage_planning.joint_operation.preparation import JointOperationPreparation
    from luggage_planning.joint_operation.preparation_profile import PreparationBudget
    from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
    from test_preparation_profile import query_and_inputs
    from test_placement_frontier import fixture
    from test_early_candidate_admission import LIMITS, measured_contacts
    request, context, inputs = query_and_inputs(30.)
    _, admission = fixture(size=(2., 2., 1.), origin=(-1., -1.), resolution=.1)
    admission.container = inputs.snapshot.world_from_container
    z = .53 + context.domain.box_wdh[2]/2
    calls, scores = [], []
    def count(*args):
        calls.append(args)
        return 7
    inputs = replace(inputs, placement_admission=admission, boundary_voxels=NS(overlap_count=count),
        placements=(PlacementCandidate('nominal', Transform((0., 0., z), (0., 0., 0., 1.))),),
        world_from_reference_tool=Transform((0., -.8, 1.), (1., 0., 0., 0.)))
    def consume(identity, joints, candidates, **kwargs):
        candidate = next(candidates)
        assert not calls  # Generating a candidate does not invoke certified scoring.
        scores.append(kwargs['solution_score'](candidate))
        target = inputs.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
        geometry = placement_geometry(candidate.predicted_attachment)
        centre, axes = geometry.at_release(target.translation, target.quaternion_xyzw, admission.release_gap_m)
        for actual, expected in zip(calls[0], (centre, geometry.conservative_dimensions_wdh, axes, admission.margin)):
            np.testing.assert_allclose(actual, expected)
        return NS(status='SEARCH_INCOMPLETE', plan=None, trace=())
    owner = JointOperationPreparation(measured_contacts(context), NS(reserve_s=.2, prepare=consume),
        context._model, LIMITS, max_center_checks=64, max_contact_proposals_per_direction=1,
        budget=PreparationBudget(60.), clock=lambda: 10.)
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args: True)
    assert response.reason == 'SEARCH_INCOMPLETE'
    assert len(calls) == 1 and scores[0][3] == 7
