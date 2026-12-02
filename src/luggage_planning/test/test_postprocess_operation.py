from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from rclpy.serialization import serialize_message
from luggage_planning.joint_operation.connection import constraint_span
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.trajectory_postprocess.operation import span_indices, leg_message, replace_leg
from luggage_planning.trajectory_postprocess.observation import ObservationPostprocessor


def leg():
    return OperationLeg('post_place_explore','retreat','request','scene',1,OPERATION_JOINTS,
        tuple(JointKnot((v,)*6,(0.,)*6,(0.,)*6,(),i*10**10)
              for i,v in enumerate((0.,.2,.4))))


def test_exact_constraint_spans_retained_and_missing_not_defaulted():
    original=leg()
    rows=[k.positions for k in original.knots]
    spans=tuple(constraint_span(a,b) for a,b in zip(rows,rows[1:]))
    anchors,constraints=span_indices(original,spans)
    assert anchors==(1,) and constraints==tuple(s.constraints_cdr for s in spans)
    for bad in ((),spans[:1],spans[::-1]):
        with pytest.raises(ValueError):span_indices(original,bad)
    # Raw winding matters, even when wrapped configurations would match.
    with pytest.raises(ValueError):span_indices(original,(replace(spans[0],start=(6.283,)*6),spans[1]))


def test_roundtrip_keeps_derivatives_and_endpoint_change_rejected():
    original=leg();message=leg_message(original)
    assert replace_leg(original,message)==original
    message.points[-1].positions[0]+=.01
    with pytest.raises(ValueError,match='ENDPOINT'):replace_leg(original,message)


def test_observation_shares_budget_across_views_and_retains_on_rejection(monkeypatch):
    import luggage_planning.trajectory_postprocess.bounded as bounded
    now=[0.]
    monkeypatch.setattr('luggage_planning.trajectory_postprocess.observation.PostprocessBudget',
        lambda total:bounded.PostprocessBudget(total,clock=lambda:now[0]))
    original=leg();proposal=leg_message(original)
    for p in proposal.points:p.time_from_start.sec//=2
    calls=[]
    def generate(frozen,**kwargs):
        calls.append(frozen);now[0]+=.8;return serialize_message(proposal)
    optimizer=ObservationPostprocessor(NS(generate=generate),'xml','srdf')
    spans=(constraint_span(original.knots[0].positions,original.knots[-1].positions),)
    def certify(candidate,limit):now[0]+=.8;return None
    kwargs=dict(operation_id='box1',scene_cdr=b'scene',velocity_limit=.2,acceleration_limit=.2,
        deadline=100.,cancelled=lambda:False,current=lambda:True,certify=certify)
    results=[optimizer.improve(original,'original-certificate',spans,**kwargs) for _ in range(3)]
    assert len(calls)==2
    assert all(r.trajectory==original and not r.adopted for r in results)
    assert results[-1].reason=='INSUFFICIENT_BUDGET'
    assert optimizer.budget.remaining_s==pytest.approx(1.8)
    optimizer.improve(original,'original-certificate',spans,**dict(kwargs,operation_id='box2'))
    assert len(calls)==3
