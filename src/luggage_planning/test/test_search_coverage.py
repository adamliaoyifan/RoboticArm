"""Coverage at the preparation/native boundary, not implementation-name checks."""
from dataclasses import replace
import json
import math
from types import SimpleNamespace

from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.planner import JointOperationPlanner, LocalEndpointEvidence
from luggage_planning.joint_operation.preparation import JointOperationPreparation
from luggage_planning.joint_operation.preparation_profile import PreparationBudget
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from test_early_candidate_admission import LIMITS, measured_contacts
from test_placement_frontier import fixture
from test_preparation_profile import query_and_inputs


def coverage_case(native_cap=6):
    request, context, inputs = query_and_inputs(30.)
    _, admission = fixture(size=(3., 2., 1.), origin=(-1.5, -1.), resolution=.1)
    admission.container = inputs.snapshot.world_from_container
    z = .53 + context.domain.box_wdh[2] / 2
    inputs = replace(inputs, placement_admission=admission, placements=tuple(
        PlacementCandidate('slot-' + str(i), Transform((x, 0., z), (0., 0., 0., 1.)))
        for i, x in enumerate((.7, 0., -.7))),
        world_from_reference_tool=Transform((0., -.8, 1.), (1., 0., 0., 0.)))
    local = []
    class Endpoints:
        def solve(self, candidate, **kwargs):
            pose = inputs.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
            local.append(pose.translation)
            return LocalEndpointEvidence(candidate.candidate_id, inputs.snapshot.model_hash,
                candidate.scenes.digests, candidate.predicted_attachment.digest(), False,
                'NO_PLACE_LOCAL_BRANCH', (), ())
    planner = JointOperationPlanner(Endpoints(), SimpleNamespace(), SimpleNamespace(),
        velocity_scale=.2, acceleration_scale=.1, certification_reserve_s=.2,
        max_candidates=native_cap, max_branch_attempts=8, clock=lambda:10.)
    owner = JointOperationPreparation(measured_contacts(context), planner, context._model, LIMITS,
        max_center_checks=64, max_contact_proposals_per_direction=1,
        budget=PreparationBudget(60.), clock=lambda:10.)
    return request, context, inputs, owner, local


def test_native_cap_cannot_be_spent_entirely_in_deep_region():
    request, context, inputs, owner, local = coverage_case()
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args:True)
    assert response.reason == 'SEARCH_INCOMPLETE', response.reason
    width = max(context.domain.box_wdh[:2])
    regions = {math.floor((1.5 - x) / width + 1e-9) for x, _, _ in local}
    assert len(local) <= 6
    assert len(regions) >= 3, (local, regions)
    assert any(x < 0 for x, _, _ in local)


def test_native_cap_checked_before_materializing_next_candidate(monkeypatch):
    import luggage_planning.joint_operation.preparation_candidates as core
    request, _, inputs, owner, local = coverage_case(native_cap=1)
    original = core.materialize_candidate
    builds = []
    def materialize(*args, **kwargs):
        builds.append(args[1].candidate_id)
        return original(*args, **kwargs)
    monkeypatch.setattr(core, 'materialize_candidate', materialize)
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., revalidate=lambda *args:True)
    assert response.reason == 'SEARCH_INCOMPLETE'
    assert len(builds) == len(local) == 1


def test_zero_atlas_seeds_and_deep_refusal_still_reach_certified_shallow_plan():
    from test_joint_operation_planner import branch, Connections, Certification
    request, _, inputs, owner, local = coverage_case(native_cap=16)
    original = owner.planner.endpoints.solve
    def solve(candidate, **kwargs):
        refused = original(candidate, **kwargs)
        if abs(local[-1][0]) < .1:
            return replace(refused, complete=True, reason='controlled reachable centre',
                           pick_branches=(branch('pick', .01),), place_branches=(branch('place', .08),))
        return refused
    owner.planner.endpoints.solve = solve
    owner.planner.connections = Connections()
    owner.planner.certification = Certification()
    owner.atlas = SimpleNamespace(augment=lambda candidate, **kw:(candidate, [('atlas_release', 'ZERO_SEEDS')]))
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
                             deadline=40., revalidate=lambda *args:True)
    assert response.success, response.reason
    assert any(abs(x) < .1 for x, _, _ in local)
    assert len(local) <= 16
    trace = json.loads(response.trace_json)
    assert any(row[0] == 'incumbent' and row[1] == response.plan.candidate_id for row in trace)


def test_finalizer_receives_incumbent_candidate_after_later_native_refusal():
    from test_joint_operation_planner import branch, Connections, Certification
    from luggage_planning.joint_operation.preparation_refresh import FinalizedPreparation
    request, _, inputs, owner, local = coverage_case(native_cap=16)
    original = owner.planner.endpoints.solve
    winner = []
    def solve(candidate, **kwargs):
        refused = original(candidate, **kwargs)
        if not winner:
            winner.append(candidate)
            return replace(refused, complete=True, reason='first complete fixture',
                           pick_branches=(branch('pick', .01),), place_branches=(branch('place', .08),))
        return refused
    owner.planner.endpoints.solve = solve
    owner.planner.connections = Connections()
    owner.planner.certification = Certification()
    called = []
    def finalize(plan, candidate, inputs, deadline):
        called.append(candidate)
        assert plan.candidate_id == winner[0].candidate_id == candidate.candidate_id
        assert candidate is winner[0]
        # A changed map may refuse even a correctly retained solution.
        return FinalizedPreparation(plan=None, map_source=None, reason='CONTROLLED_MAP_CHANGED')
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
                             deadline=40., revalidate=lambda *args:True, finalize=finalize)
    assert called and not response.success
    assert response.reason == 'CONTROLLED_MAP_CHANGED'
