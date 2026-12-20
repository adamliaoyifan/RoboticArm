"""G2: actual proposal, refresh and runtime boundaries, not six predicate aliases.

Synthetic measured geometry and maps only. Native collision and contact quality
are covered separately; the refresh native certificate here is an explicit spy.
Each of 16 transforms visits all six entries once, with safe and wall-edge
controls. Floor/stack intent filters proposals; it never alters a bound body.
"""
from dataclasses import asdict, replace
import hashlib
import itertools
import json
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message

from luggage_mapping.observer import ObserverVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface, freeze
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.attachment.attachment_geometry_transport import geometry_to_message, geometry_from_message
from luggage_planning.joint_operation.contracts import seal_operation_plan
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.preparation_refresh import LatestMapFinalizer, RefreshCapture
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.joint_operation.scenes import build_operation_scenes
from luggage_planning.joint_operation.planner import OperationCandidate, OperationCertification
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot, proposal_scene_hash
from luggage_planning.place.place_service import pose_message
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from test_placement_prior_requests import confirmed_grid
from test_joint_operation_scenes import baseline
from test_joint_operation_contracts import example_plan

I=Transform((0.,0.,0.),(0.,0.,0.,1.))
LIMITS=EnvelopeLimits(5.,(.1,.1,.1),(0.,0.),.005)
ENTRIES=('default','explicit','floor','stack','refresh','settled')


def fixture(revision=3):
    base=confirmed_grid();record=base.record();metadata=json.loads(base.confirmation_json)
    record.update(scene_revision='scene',stamp_ns=10,map_revision=revision)
    # Left/right halves contain floor / an observed .3m high support.
    states=np.ones((10,10,10),dtype=np.uint8)
    states[:3,:,5:]=2
    for x in range(5,10):
        record['state'][x]=['occupied']*10
        record['surface_z_container'][x]=[.55]*10
    source=OperationMapSource('scene',record['geometry_hash'],1,revision,revision,10,
        'a'*64,'ros',4,hashlib.sha256(str(revision).encode()).hexdigest())
    record['content_digest']=source.content_sha256
    metadata.update(source='observer',observer_source=asdict(source))
    surface=ConfirmedSurface(freeze(record),b'explicit-fixture-surface',freeze(metadata))
    volume=ObserverVolume(source,.1,(-.5,-.5,.25),(10,10,10),states.tobytes(),(True,)*1000)
    scene=deserialize_message(baseline().scene_cdr,PlanningScene)
    snap=build_private_snapshot(surface,scene,'model',I,collision_margin_m=0.,volume=volume)
    return RefreshCapture(surface,volume,source,scene,snap)


def slot(target):
    return pose_message(dict(contract_version=2,kind='pose',frame_id='container_link',length_unit='m',
        stamp_ns=0,time_basis='scene',scene_revision='scene',request_id='matrix',reference='box_center',
        orientation_semantics='box_axis_pi',position=target.translation,quaternion_xyzw=target.quaternion_xyzw))


def refresh_verdict(old,fresh,g,target,admission=None,*,source_current=None,capture=None):
    original=example_plan()
    settled,released,tool,entry,retreat=placement_waypoints(I,target,
        Transform(g.t_tool_box_translation,g.t_tool_box_quaternion_xyzw).inverse(),measured_height=.2)
    plan=seal_operation_plan(replace(original,identity=replace(original.identity,
        geometry_hash=old.source.geometry_hash,map_revision=old.source.map_revision,
        snapshot_id=hashlib.sha256(repr(old.snapshot.identity).encode()).hexdigest()),
        predicted_attachment=g,world_from_pick_box=original.world_from_pick_tool.compose(
            Transform(g.t_tool_box_translation,g.t_tool_box_quaternion_xyzw)),
        world_from_place_box=released,world_from_place_tool=tool,world_from_settled_box=settled,plan_digest=''))
    scenes=build_operation_scenes(old.snapshot,pickup_object_id='pickup_box',geometry=g,
        world_from_pick_box=plan.world_from_pick_box,world_from_settled_box=settled)
    if admission is not None:
        from luggage_packing.continuous_support import support_candidate_id
        plan=seal_operation_plan(replace(plan,plan_digest='',
            candidate_id=support_candidate_id(plan.candidate_id,admission.support_params)))
    candidate=OperationCandidate(plan.candidate_id,plan.world_from_pick_box,plan.world_from_pick_tool,released,tool,
        settled,g,scenes,plan.world_from_pick_tool,plan.world_from_pick_tool,entry,retreat)
    calls=[]
    def certify(draft,updated,**kwargs):
        calls.append(updated.predicted_attachment.digest())
        return OperationCertification(draft.identity,draft.candidate_id,draft.plan_digest,
            updated.scenes.digests,True,'explicit native spy','fixture-certificate')
    finalizer=LatestMapFinalizer(original_surface=old.surface,original_source=old.source,
        original_snapshot=old.snapshot,baseline_hash=proposal_scene_hash(old.baseline),
        capture=capture or (lambda deadline:fresh),
        read_baseline=lambda deadline:fresh.baseline,
        source_current=source_current or (lambda value,deadline:value==fresh.source),
        observation_current=lambda deadline:True,certification=NS(certify=certify),clock=lambda:0.)
    inputs=NS(snapshot=old.snapshot,placement_admission=admission or BoundPlacementAdmission(old.surface,old.volume,I,
        release_gap_m=.05))
    result=finalizer.finalize(plan,candidate,inputs,30.)
    return result.plan is not None,result.reason,calls


@pytest.mark.parametrize('offset,tilt,heading',itertools.product((0.,.025),(0.,.02),range(4)))
@pytest.mark.parametrize('entry',ENTRIES)
def test_actual_entry_preserves_bound_geometry_and_phase_admission(offset,tilt,heading,entry,tmp_path):
    old,fresh=fixture(),fixture(4)
    g=freeze_geometry((.2,.1,.2),(offset,0.,.1),
        (math.cos(tilt/2),0.,math.sin(tilt/2),0.),LIMITS)
    assert geometry_from_message(geometry_to_message(g)).digest()==g.digest()
    heading_q=(0.,0.,math.sin(heading*math.pi/4),math.cos(heading*math.pi/4))
    # Same floor / upper targets across all entries. Wall edge has nominal
    # contact inside the hull but the complete release body crosses it.
    safe_targets=[Transform((x,0.,z),heading_q) for x,z in ((-.25,.35),(.25,.65))]
    edge_targets=[Transform((x,.45 if heading%2==0 else .4,z),heading_q)
        for x,z in ((-.25,.35),(.25,.65))]
    admission=BoundPlacementAdmission(old.surface,old.volume,I,release_gap_m=.05)
    outputs=[]
    for layer,(safe,edge_target) in enumerate(zip(safe_targets,edge_targets)):
        for control,target in (('safe',safe),('wall',edge_target)):
            expected=admission.check(g,target)
            assert expected['accepted'] is (control=='safe'),expected
            record=dict(entry=entry,offset=offset,tilt=tilt,heading=heading,layer=layer,control=control,
                geometry_digest=g.digest(),target=asdict(target),expected=expected)
            if entry in ('default','explicit','floor','stack'):
                req=PrepareJointOperationV2.Request(candidate_limit=8)
                req.detection.width,req.detection.depth,req.detection.height=g.measured_dimensions_wdh
                if entry=='explicit':req.slots=[slot(target)]
                elif entry in ('floor','stack'):req.placement_task_mode=entry
                records=[]
                root=NS(revision='scene',limits=LIMITS,margin=0.,vertical_margin=0.,slot_limit=32,pickup_id='pickup_box',
                    _record=lambda kind,data:records.append((kind,data)))
                try:
                    proposals=JointOperationPrepareNode._placements(root,req,old.surface,old.volume)
                except ValueError as error:
                    assert entry=='explicit' and str(error)=='REQUESTED_SLOT_NOT_GEOMETRICALLY_ADMITTED'
                    assert not expected['accepted']
                    record.update(accepted=False,reason=str(error),stage='nominal_proposal_admission')
                    outputs.append(record)
                    continue
                assert proposals
                if entry in ('floor','stack'):
                    assert all((p.container_from_box.translation[2]-.1>.35)==(entry=='stack') for p in proposals)
                # Proposal generators have no concrete grasp. Exercise their
                # actual candidate-binding boundary with this frozen contact.
                candidate=NS(predicted_attachment=g,world_from_settled_box=target)
                actual=admission(candidate)
                record.update(proposals=len(proposals),selected_layer_applicable=
                    entry not in ('floor','stack') or (layer==1)==(entry=='stack'),actual=actual)
                assert actual==expected
            elif entry=='refresh':
                accepted,reason,calls=refresh_verdict(old,fresh,g,target)
                assert accepted==expected['accepted'],(reason,expected)
                assert calls==([g.digest()] if accepted else [])
                record.update(accepted=accepted,reason=reason,native_certificate_digests=calls)
            else:
                captured=[]
                root=NS(released=False,release_gap_m=.05,last_map=old,container=I,margin=0.,vertical_margin=0.,
                    record=lambda kind,data:captured.append(json.loads(data)))
                accepted=OperationRuntimePorts.settled_admission(root,old.snapshot,g,target)
                assert accepted==expected['accepted']
                assert captured[0]['geometry_digest']==g.digest()
                record.update(accepted=accepted,verdict=captured[0])
            outputs.append(record)
    (tmp_path/'entry.json').write_text(json.dumps(outputs,indent=2))
