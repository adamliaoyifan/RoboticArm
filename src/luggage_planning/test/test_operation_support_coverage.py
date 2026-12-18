"""Separate physical contact from post-release column evidence."""
from dataclasses import replace
import json

import pytest

from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.proposal_support import ProposalSupport
from luggage_planning.joint_operation.release_coverage import release_coverage
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from test_placement_prior_requests import confirmed_grid, confirmed_volume


@pytest.mark.parametrize('support,coverage', [(.6,.6),(.8,.6),(.6,.8),(.8,.8),(.7,.7)])
def test_seven_tenths(support, coverage):
    # Seven raised columns across a ten-column footprint in a separate map.
    grid = confirmed_grid()
    data = grid.record()
    for x in range(3, 6):
        for y in range(3, 5):
            data['state'][x][y] = 'occupied'
            data['surface_z_container'][x][y] = .35
    data['state'][6][3] = 'occupied'
    data['surface_z_container'][6][3] = .35
    grid = replace(grid, record_json=json.dumps(data).encode())
    dimensions = (.5,.2,.2)
    target = Transform((.05,-.1,.45),(0.,0.,0.,1.))
    payload = freeze_geometry(dimensions,(0.,0.,.1),(1.,0.,0.,0.),load_attachment_geometry_policy())
    gate = BoundPlacementAdmission(grid, confirmed_volume(), Transform((0.,0.,0.),(0.,0.,0.,1.)),
                                   release_gap_m=.05, min_support_ratio=support)
    verdict = gate.check(payload,target)
    assert verdict['admission_inputs']['solver_params']['min_support_ratio'] == support
    assert verdict['accepted'] == (support <= .7), verdict.get('reason')
    proposal = ProposalSupport(gate.surface, dimensions, min_support_ratio=gate.min_support_ratio)
    assert (proposal.rebind(target) is not None) == (support <= .7)

    # No operation is dispatched to obtain this independent release evidence.
    top = dict(resolution_m=.1, origin_xy_container=[-.2,-.2],
               state=[['occupied']*2 for _ in range(5)],
               surface_z_container=[[.55]*2]*3+[[.55,.35],[.35,.35]])
    observed = release_coverage(top, target, dimensions, min_observed_ratio=coverage)
    assert observed['observed_ratio'] == .7
    assert observed['accepted'] == (coverage <= .7)
