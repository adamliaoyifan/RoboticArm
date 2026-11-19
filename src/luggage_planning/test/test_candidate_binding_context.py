"""R1: a request validates pickup ownership once without sharing mutable scenes."""
from dataclasses import FrozenInstanceError, replace
import json
import gzip
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
import rclpy.serialization as serialization
from shape_msgs.msg import SolidPrimitive
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.candidates import (
    CandidateBindingContext, bind_candidate_geometry, propose_contact,
)
from luggage_planning.joint_operation.candidate_geometry import materialize_candidate
from luggage_planning.joint_operation.preparation import JointOperationPreparation
from luggage_planning.joint_operation.planner import JointSeedHint
from luggage_planning.joint_operation.preparation_profile import PreparationBudget
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from test_early_candidate_admission import LIMITS, measured_contacts
from test_preparation_profile import query_and_inputs
from test_joint_operation_candidates import placed_pose


def binding_fixture(association='absent'):
    request, observed, inputs = query_and_inputs(30.)
    domain = observed.domain
    scene = serialization.deserialize_message(inputs.snapshot.scene_cdr, PlanningScene)
    if association != 'absent':
        box = CollisionObject(id='pickup_box', operation=CollisionObject.ADD)
        box.header.frame_id = 'world'
        box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(domain.box_wdh))]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = domain.box_xyz_world
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = domain.box_quaternion_xyzw
        box.primitive_poses = [pose]
        if association == 'foreign':
            box.primitive_poses[0].position.x += .1
        elif association == 'other_id':
            box.id = 'unrelated_box'
        scene.world.collision_objects.append(box)
        if association == 'duplicate':
            scene.world.collision_objects.append(box)
    snapshot = replace(inputs.snapshot, scene_cdr=serialization.serialize_message(scene))
    slots = tuple(PlacementCandidate('binding-'+str(index), placed_pose(index*.13)) for index in range(4))
    proposal = propose_contact(domain, observed._model, query_id='binding-contact',
        world_from_place_box=snapshot.world_from_container.compose(slots[0].container_from_box),
        desired_world_from_tool=Transform((0., -.8, 1.), (1., 0., 0., 0.)), max_center_checks=64)
    evidence = measured_contacts(observed).evaluate(domain, request.detection,
        [proposal.to_message()], observed._model)
    assert evidence.complete and evidence.contacts
    return request, domain, snapshot, slots, evidence.contacts[0]


def count_deserializations(monkeypatch):
    calls = []
    original = serialization.deserialize_message
    def counted(raw, message_type):
        calls.append((raw, message_type))
        return original(raw, message_type)
    monkeypatch.setattr(serialization, 'deserialize_message', counted)
    return calls


@pytest.mark.parametrize('association', ['absent', 'matching', 'other_id'])
def test_one_decode_for_all_binds_and_exact_output_scene_ownership(association, monkeypatch):
    request, domain, snapshot, slots, contact = binding_fixture(association)
    before = (snapshot.scene_cdr, snapshot.surface_cdr, snapshot.identity, domain.digest(), contact)
    kwargs = dict(pickup_object_id='pickup_box', observation_id=request.observation_id)
    seeds = dict(pick_entry_seeds=(JointSeedHint('pick', (.1,)*6),),
        place_entry_seeds=(JointSeedHint('place', (.2,)*6),))
    expected = tuple(bind_candidate_geometry(snapshot, domain, contact, slot, LIMITS,
        rank=index, **kwargs, **seeds) for index, slot in enumerate(slots))
    with monkeypatch.context() as patch:
        calls = count_deserializations(patch)
        context = CandidateBindingContext(snapshot, domain, LIMITS, **kwargs)
        actual = tuple(context.bind(contact, slot, rank=index, **seeds) for index, slot in enumerate(slots))
        assert len(calls) == 1
        assert calls[0] == (snapshot.scene_cdr, PlanningScene)
        assert actual == expected
    evidence_root = os.environ.get('BINDING_CONTEXT_EVIDENCE')
    directory = Path(evidence_root)/association if evidence_root else None
    if directory:
        directory.mkdir(parents=True, exist_ok=False)
        (directory/'source_scene.cdr.gz').write_bytes(gzip.compress(snapshot.scene_cdr))
    for index, (bound, reference) in enumerate(zip(actual, expected)):
        result = materialize_candidate(snapshot, bound, pickup_object_id='pickup_box')
        baseline = materialize_candidate(snapshot, reference, pickup_object_id='pickup_box')
        assert result.candidate_id == baseline.candidate_id
        for phase in ('pick', 'carry', 'retreat'):
            result_cdr = result.scenes.for_phase(phase).scene_cdr
            baseline_cdr = baseline.scenes.for_phase(phase).scene_cdr
            if directory:
                (directory/f'{index}_{phase}_context.cdr.gz').write_bytes(gzip.compress(result_cdr))
                (directory/f'{index}_{phase}_standalone.cdr.gz').write_bytes(gzip.compress(baseline_cdr))
            # ROS CDR alignment padding need not have deterministic byte values.
            assert serialization.deserialize_message(result_cdr, PlanningScene) == serialization.deserialize_message(baseline_cdr, PlanningScene)
    assert (snapshot.scene_cdr, snapshot.surface_cdr, snapshot.identity, domain.digest(), contact) == before


@pytest.mark.parametrize('association', ['foreign', 'duplicate'])
def test_conflicting_pickup_refused_by_context_and_standalone(association, monkeypatch):
    request, domain, snapshot, slots, contact = binding_fixture(association)
    before = snapshot.scene_cdr
    calls = count_deserializations(monkeypatch)
    for create in (
        lambda: CandidateBindingContext(snapshot, domain, LIMITS, 'pickup_box', request.observation_id),
        lambda: bind_candidate_geometry(snapshot, domain, contact, slots[0], LIMITS,
            pickup_object_id='pickup_box', observation_id=request.observation_id, rank=0),
    ):
        with pytest.raises(ValueError, match='PICKUP_OBJECT_ASSOCIATION_CONFLICT'):
            create()
    assert len(calls) == 2
    assert snapshot.scene_cdr == before


def test_fresh_request_and_map_revalidate_and_bind_to_new_identity(monkeypatch):
    request, domain, snapshot, slots, contact = binding_fixture()
    calls = count_deserializations(monkeypatch)
    original = CandidateBindingContext(snapshot, domain, LIMITS, 'pickup_box', request.observation_id)
    fresh = CandidateBindingContext(snapshot, domain, LIMITS, 'pickup_box', request.observation_id)
    changed = CandidateBindingContext(replace(snapshot, map_revision=snapshot.map_revision+1),
        domain, LIMITS, 'pickup_box', request.observation_id)
    assert len(calls) == 3
    assert fresh is not original
    assert fresh.bind(contact, slots[0], rank=0) == original.bind(contact, slots[0], rank=0)
    assert changed.bind(contact, slots[0], rank=0).candidate_id != original.bind(contact, slots[0], rank=0).candidate_id
    assert len(calls) == 3
    with pytest.raises(FrozenInstanceError):
        original.snapshot = changed.snapshot
    with pytest.raises(TypeError):
        original.bind(contact, slots[0], rank=0, snapshot=changed.snapshot)
    with pytest.raises(ValueError, match='immutable pinned binding inputs required'):
        CandidateBindingContext(SimpleNamespace(**snapshot.__dict__), domain, LIMITS,
            'pickup_box', request.observation_id)


def test_changed_observation_revalidates_and_refuses_old_contact(monkeypatch):
    request, domain, snapshot, slots, contact = binding_fixture()
    calls = count_deserializations(monkeypatch)
    context = CandidateBindingContext(snapshot, replace(domain, stamp_ns=domain.stamp_ns+1),
        LIMITS, 'pickup_box', request.observation_id)
    with pytest.raises(ValueError, match='measured directed contact receipt required'):
        context.bind(contact, slots[0], rank=0)
    assert len(calls) == 1


@pytest.mark.parametrize('stop', ['cancelled', 'deadline'])
def test_cancelled_or_expired_preparation_never_reuses_context_or_calls_native(stop, monkeypatch):
    request, observed, inputs = query_and_inputs(30.)
    def forbidden(*args, **kwargs):
        pytest.fail('stopped request reached native or contact work')
    owner = JointOperationPreparation(SimpleNamespace(evaluate=forbidden),
        SimpleNamespace(reserve_s=.2, prepare=forbidden), observed._model, LIMITS,
        max_center_checks=64, budget=PreparationBudget(60.), clock=lambda:10.)
    calls = count_deserializations(monkeypatch)
    for _ in range(2):
        response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
            deadline=9. if stop == 'deadline' else 40., revalidate=forbidden,
            cancelled=lambda: stop == 'cancelled')
        assert response.reason == 'CANCELLED_OR_DEADLINE'
        assert not response.success and not response.plan.plan_digest
        rows = json.loads(response.trace_json)
        assert sum(row[0] == 'timing' and row[2] == 'pickup_association' for row in rows) == 1
    assert len(calls) == 2
