"""One frozen geometry owns grid parity and the shared hard placement gates."""
from types import SimpleNamespace
import math
import pytest
from test_joint_operation_observer import configuration,snapshot
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.placement_prior.requests import admit_placement_targets
from luggage_planning.placement_prior.task_slots import observed_placement_slots


def test_frozen_dimensions_regenerate_slots_instead_of_reusing_old_grid_parity(tmp_path):
    cfg,_,_=configuration(tmp_path,size=(.8,.8,1.),floor=.53,resolution=.02)
    captured=snapshot(cfg,[1]*math.prod(cfg.dimensions_xyz))
    limits=load_attachment_geometry_policy()
    old=(.20,.13,.12);fresh=(.21,.11,.12)
    old_slots,_=observed_placement_slots(captured.surface,captured.volume,old,'floor',
        limits=limits,margin=.02,vertical_margin=0.)
    assert old_slots and not all(admit_placement_targets(captured.surface,fresh,old_slots,volume=captured.volume))
    records=[]
    owner=SimpleNamespace(limits=limits,margin=.02,vertical_margin=0.,_record=lambda *args:records.append(args))
    request=SimpleNamespace(placement_task_mode='floor',slots=[],detection=SimpleNamespace(
        width=fresh[0],depth=fresh[1],height=fresh[2]))
    selected=JointOperationPrepareNode._placements(owner,request,captured.surface,captured.volume)
    assert selected and all(admit_placement_targets(captured.surface,fresh,
        tuple(p.container_from_box for p in selected),volume=captured.volume))
    assert records and all(p.container_from_box.translation[2]-fresh[2]/2==pytest.approx(.53) for p in selected)


@pytest.mark.parametrize('mode,slots',[('unknown',[]),('floor',[object()])])
def test_ambiguous_intent_is_refused(mode,slots):
    request=SimpleNamespace(placement_task_mode=mode,slots=slots,
        detection=SimpleNamespace(width=.2,depth=.1,height=.1))
    with pytest.raises(ValueError,match='AMBIGUOUS_OR_UNKNOWN_PLACEMENT_TASK'):
        JointOperationPrepareNode._placements(SimpleNamespace(),request,None,None)


def test_automatic_membership_matches_request_budget_and_retains_interior(tmp_path):
    cfg,_,_=configuration(tmp_path,size=(.8,.8,1.),floor=.53,resolution=.02)
    captured=snapshot(cfg,[1]*math.prod(cfg.dimensions_xyz))
    owner=SimpleNamespace(limits=load_attachment_geometry_policy(),margin=.02,
        vertical_margin=0.,slot_limit=256)
    request=SimpleNamespace(placement_task_mode='',slots=[],candidate_limit=8,
        detection=SimpleNamespace(width=.2,depth=.14,height=.12))
    pool=JointOperationPrepareNode._placements(owner,request,captured.surface,captured.volume)
    # The preferred slots precede the remaining proposals for later batches.
    assert len(pool) > request.candidate_limit
    selected=pool[:request.candidate_limit]
    assert len({p.slot_id for p in selected}) == 8
    xy=[p.container_from_box.translation[:2] for p in selected]
    assert min(math.hypot(*p) for p in xy)<.04
    assert max(math.hypot(*p) for p in xy)>.2

    # With four slots, the four headings use the whole preference budget.
    request.candidate_limit=4
    smaller=JointOperationPrepareNode._placements(owner,request,captured.surface,captured.volume)
    assert {p.slot_id for p in smaller} == {p.slot_id for p in pool}
    assert smaller[:4] == selected[:4]
    assert smaller[:8] != selected
    assert all(admit_placement_targets(captured.surface,(.2,.14,.12),
        tuple(p.container_from_box for p in pool),volume=captured.volume))
