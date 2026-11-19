"""Verified contact opportunities through the real preparation and planner caps."""
from dataclasses import replace
import json
import pytest
from types import SimpleNamespace

from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.planner import JointOperationPlanner, LocalEndpointEvidence
from luggage_planning.joint_operation.preparation import JointOperationPreparation
from luggage_planning.joint_operation.preparation_profile import PreparationBudget
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from test_early_candidate_admission import LIMITS, measured_contacts
from test_joint_operation_planner import branch
from test_placement_frontier import fixture
from test_preparation_profile import query_and_inputs


@pytest.mark.parametrize('native_cap',[2,8])
def test_alternate_verified_contact_reaches_native_before_eight_branch_cap(native_cap):
    request, context, inputs = query_and_inputs(30.)
    _, admission = fixture(size=(2.,2.,1.),origin=(-1.,-1.),resolution=.1)
    admission.container = inputs.snapshot.world_from_container
    z = .53 + context.domain.box_wdh[2]/2
    # Four independent placement/contact streams with the same actual heading
    # alternatives; each geometry has well over eight frontier targets.
    inputs = replace(inputs,placement_admission=admission,placements=tuple(
        PlacementCandidate('slot-'+str(i),Transform((.32,y,z),(0.,0.,0.,1.)))
        for i,y in enumerate((-.25,-.1,.1,.25))),
        world_from_reference_tool=Transform((0.,-.8,1.),(1.,0.,0.,0.)))
    local, carries = [], []
    class Endpoints:
        def solve(self,candidate,**kwargs):
            target = inputs.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
            boundary = candidate.candidate_id.startswith('frontier-')
            local.append((candidate.candidate_id,candidate.predicted_attachment.digest(),
                          target.translation,boundary))
            return LocalEndpointEvidence(candidate.candidate_id,inputs.snapshot.model_hash,
                candidate.scenes.digests,candidate.predicted_attachment.digest(),True,'controlled native',
                () if boundary else (branch('p0',.01),branch('p1',.04)),
                () if boundary else (branch('s0',.08),))
    class Connections:
        def connect(self,snapshot,start,goal,**kwargs):
            carries.append(kwargs['request_id'])
            return GeometricConnection(False,False,'controlled connection refusal')
    planner = JointOperationPlanner(Endpoints(),Connections(),SimpleNamespace(),
        velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=.2,
        max_candidates=native_cap,max_branch_attempts=8,max_branch_attempts_per_candidate=2,
        clock=lambda:10.)
    owner = JointOperationPreparation(measured_contacts(context),planner,context._model,LIMITS,
        max_center_checks=64,max_contact_proposals_per_direction=1,
        budget=PreparationBudget(60.),clock=lambda:10.)
    response = owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=40.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE',response.reason
    assert len(local)<=native_cap and len(carries)<=8
    assert local[0][3] and not local[1][3],local
    if native_cap==2:
        assert len(local)==2 and len(carries)==2
        return
    assert len({row[1] for row in local})>=2,local
    # First pair remains adjacent for each contact, and the other verified
    # contact gets this same pair before a lower-ranked pair consumes the cap.
    assert len(local)>=4,local
    assert local[0][3] and not local[1][3],local
    assert local[2][3] and not local[3][3],local
    assert local[0][2]==local[2][2] and local[1][2]==local[3][2]
    assert local[0][1]==local[1][1] != local[2][1]==local[3][1]
    trace=json.loads(response.trace_json)
    assert any(row[0]=='placement_frontier' and len(row[-1])>8 for row in trace)
    assert sum(row[0]=='timing' and row[2]=='pickup_association' for row in trace)==1


def test_shared_frontier_resumes_rejected_windows_before_nominal_centre(monkeypatch):
    import luggage_planning.joint_operation.preparation as core
    request,context,inputs=query_and_inputs(30.)
    _,admission=fixture(size=(2.,2.,1.),origin=(-1.,-1.),resolution=.1)
    admission.container=inputs.snapshot.world_from_container
    z=.53+context.domain.box_wdh[2]/2
    next_deep=PlacementCandidate('continued-deep',Transform((.32,0.,z),(0.,0.,0.,1.)))
    # Four consumers share the same geometry cursor. Two complete refused
    # windows must not be interpreted as exhaustion or a centre fallback.
    created=[]
    class Cursor:
        def __init__(self,placements,geometry,admission,*,ranking):
            self.admission_count=0
            self.exhausted=False
            self.ranking=ranking
            self.calls=[]
            created.append(self)
        def advance(self,proposal_limit,**kwargs):
            count=min(proposal_limit,257-self.admission_count)
            self.calls.append((self.admission_count,count))
            self.admission_count+=count
            self.exhausted=self.admission_count==257
            accepted=(next_deep,) if self.exhausted else ()
            return SimpleNamespace(new_placements=accepted,proposed_count=count,
                rejected_count=count-len(accepted),raw_generated_count=self.admission_count,
                admission_count=self.admission_count,pending_count=257-self.admission_count,
                buffered_count=0,exhausted=self.exhausted)
    monkeypatch.setattr(core,'FrontierCursor',Cursor)
    inputs=replace(inputs,placement_admission=admission,placements=tuple(
        PlacementCandidate('nominal-'+str(i),Transform((0.,y,z),(0.,0.,0.,1.)))
        for i,y in enumerate((-.25,-.1,.1,.25))),
        world_from_reference_tool=Transform((0.,-.8,1.),(1.,0.,0.,0.)))
    native=[]
    def consume(identity,joints,candidates,**kwargs):
        native.append(next(candidates))
        return SimpleNamespace(status='SEARCH_INCOMPLETE',plan=None,trace=())
    owner=JointOperationPreparation(measured_contacts(context),
        SimpleNamespace(reserve_s=.2,prepare=consume),context._model,LIMITS,
        max_center_checks=64,max_contact_proposals_per_direction=1,
        budget=PreparationBudget(60.),clock=lambda:10.)
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=40.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE',response.reason
    assert native[0].candidate_id.startswith('continued-deep:')
    assert len(created)==1
    assert created[0].calls==[(0,128),(128,128),(256,1)]
    trace=json.loads(response.trace_json)
    progress=[row[3] for row in trace if row[0]=='placement_frontier_progress']
    assert [row['pending'] for row in progress]==[129,1,0]
    assert [row['exhausted'] for row in progress]==[False,False,True]
