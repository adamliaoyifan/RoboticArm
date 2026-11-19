"""Production preparation refuses geometry before materializing private scenes."""
from dataclasses import replace
import json
from types import SimpleNamespace

import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_perception.directed_suction_service import DirectedSuctionService
from luggage_planning.joint_operation.contacts import contact_query, contact_evidence
from luggage_planning.joint_operation.candidates import bind_candidate_geometry, candidate_for_contact
from luggage_planning.joint_operation.candidate_geometry import materialize_candidate
from luggage_planning.joint_operation.preparation import JointOperationPreparation
from luggage_planning.joint_operation.preparation_profile import PreparationBudget
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from test_preparation_profile import query_and_inputs
from test_joint_operation_candidates import service_response, placed_pose
from test_placement_frontier import fixture


LIMITS = EnvelopeLimits(5.,(.1,.1,.1),(.01,.02),.005)


def measured_contacts(context):
    service = DirectedSuctionService(clock=lambda:0.)
    service.replace_context(context)
    class Contacts:
        def evaluate(self,domain,detection,queries,model,**kwargs):
            query=contact_query(domain,detection,queries,model,budget_s=1.)
            return contact_evidence(service.handle(query,service_response()),query,domain,model)
    return Contacts()


def test_all_unknown_volume_never_materializes_a_scene(monkeypatch):
    from luggage_packing.placement_volume_query import KnownFreeVolume
    import luggage_planning.joint_operation.preparation as core
    request,context,inputs = query_and_inputs(30.)
    surface,admission = fixture(size=(2.,2.,1.),origin=(-1.,-1.),resolution=.1)
    admission.volume = KnownFreeVolume(dict(resolution=.1,nx=20,ny=20,nz=10,
        origin_xy=(-1.,-1.),floor_z=.53,states=[0]*4000,active=[True]*4000))
    admission.container = inputs.snapshot.world_from_container
    pose = Transform((0.,0.,.53+context.domain.box_wdh[2]/2),(0.,0.,0.,1.))
    inputs = replace(inputs,placement_admission=admission,
        placements=(PlacementCandidate('unknown-slot',pose),),
        world_from_reference_tool=Transform((0.,-.8,1.),(1.,0.,0.,0.)))
    def forbidden(*args,**kwargs):pytest.fail('rejected volume materialized scenes')
    monkeypatch.setattr(core,'materialize_candidate',forbidden)
    native=[]
    def consume(identity,joints,candidates,**kwargs):
        native.extend(candidates)
        return SimpleNamespace(status='SEARCH_INCOMPLETE',plan=None,trace=())
    owner=JointOperationPreparation(measured_contacts(context),
        SimpleNamespace(reserve_s=.2,prepare=consume),context._model,LIMITS,
        max_center_checks=64,budget=PreparationBudget(60.),clock=lambda:10.)
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=40.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE',response.reason
    assert not native
    rows=json.loads(response.trace_json)
    decisions=[r[2] for r in rows if r[0]=='bound_placement_admission']
    assert decisions and not any(v['accepted'] for v in decisions)
    assert not any(r[0]=='timing' and r[2]=='candidate_scenes' for r in rows)


def test_materialized_geometry_matches_composed_candidate_and_preserves_source():
    from luggage_planning.joint_operation.candidates import propose_contact
    request,context,inputs=query_and_inputs(30.)
    slot=PlacementCandidate('equivalence',placed_pose(0.))
    proposal=propose_contact(context.domain,context._model,query_id='contact',
        world_from_place_box=inputs.snapshot.world_from_container.compose(slot.container_from_box),
        desired_world_from_tool=Transform((0.,-.8,1.),(1.,0.,0.,0.)),max_center_checks=64)
    evidence=measured_contacts(context).evaluate(context.domain,request.detection,
        [proposal.to_message()],context._model)
    kwargs=dict(pickup_object_id=inputs.pickup_object_id,observation_id=request.observation_id,rank=0)
    before=inputs.snapshot.scene_cdr
    bound=bind_candidate_geometry(inputs.snapshot,context.domain,evidence.contacts[0],slot,LIMITS,**kwargs)
    assert not hasattr(bound,'scenes')
    actual=materialize_candidate(inputs.snapshot,bound,pickup_object_id=inputs.pickup_object_id)
    expected=candidate_for_contact(inputs.snapshot,context.domain,evidence.contacts[0],slot,LIMITS,**kwargs)
    assert actual.candidate_id==expected.candidate_id
    for phase in ('pick','carry','retreat'):
        a=deserialize_message(actual.scenes.for_phase(phase).scene_cdr,PlanningScene)
        b=deserialize_message(expected.scenes.for_phase(phase).scene_cdr,PlanningScene)
        assert a==b
    assert inputs.snapshot.scene_cdr==before


def test_admitted_floor_branch_survives_slice_expiry_before_materialization(monkeypatch):
    import luggage_planning.joint_operation.preparation as core
    request,context,inputs=query_and_inputs(30.)
    surface,admission=fixture(size=(2.,2.,1.),origin=(-1.,-1.),resolution=.1)
    admission.container=inputs.snapshot.world_from_container
    now=[0.]
    paused=[]
    class ExpiringAdmission:
        def __getattr__(self,name):return getattr(admission,name)
        def __call__(self,candidate):
            verdict=admission(candidate)
            if verdict['accepted'] and not paused:
                paused.append(candidate.candidate_id)
                now[0]=24. # Search slice ends at .8*(30-.2)=23.84.
            return verdict
    floor_pose=Transform((0.,0.,.53+context.domain.box_wdh[2]/2),(0.,0.,0.,1.))
    upper_pose=Transform((0.,0.,floor_pose.translation[2]+.3),(0.,0.,0.,1.))
    inputs=replace(inputs,placement_admission=ExpiringAdmission(),placements=(
        PlacementCandidate('floor',floor_pose),PlacementCandidate('upper',upper_pose)),
        world_from_reference_tool=Transform((0.,-.8,1.),(1.,0.,0.,0.)))
    # No extra frontier targets: exercise a pending admitted branch at the
    # preparation/scheduler boundary, with real measured contacts/admission.
    monkeypatch.setattr(core,'bound_frontier',lambda *args,**kwargs:SimpleNamespace(
        new_placements=(),proposed_count=0,rejected_count=0,region_width_m=1.,search_incomplete=False))
    monkeypatch.setattr(core,'pair_boundary_continuations',lambda *args,**kwargs:())
    native=[]
    def consume(identity,joints,candidates,**kwargs):
        native.extend(candidates)
        return SimpleNamespace(status='SEARCH_INCOMPLETE',plan=None,trace=())
    owner=JointOperationPreparation(measured_contacts(context),
        SimpleNamespace(reserve_s=.2,prepare=consume),context._model,LIMITS,
        max_center_checks=64,budget=PreparationBudget(60.),clock=lambda:now[0])
    response=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
        deadline=30.,revalidate=lambda *args:True)
    assert response.reason=='SEARCH_INCOMPLETE',response.reason
    assert paused and paused[0] in [candidate.candidate_id for candidate in native]
    phases=[row[1] for row in json.loads(response.trace_json) if row[0]=='search_phase']
    assert phases==['floor','upper','floor_continuation']
