"""The shared workflow must retain successful plans in every scheduler owner."""
from dataclasses import replace
import pytest
from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner
from luggage_planning.joint_operation.joint_planner import JointSearchPlanner
from luggage_planning.joint_operation.shared_planner import SharedOperationPlanner
from luggage_planning.joint_operation.connection import constraint_span
from test_joint_search import bundle
from test_joint_operation_planner import Connections


@pytest.mark.parametrize('planner_type',[SharedOperationPlanner,JointSearchPlanner,BatchedSearchPlanner])
def test_certified_incumbent_and_exact_constraint_provenance_survive_retention(planner_type):
    context,candidate,clock,phases,_,certificate,_=bundle()
    class WithProvenance(Connections):
        max_edge_s=2.
        def connect(self,snapshot,start,goal,**kwargs):
            result=super().connect(snapshot,start,goal,**kwargs)
            return replace(result,constraint_spans=(constraint_span(start,goal),)) if result.success else result
    connections=WithProvenance()
    planner=planner_type(None,connections,certificate,phase_port=phases,
        velocity_scale=.2,acceleration_scale=.1,certification_reserve_s=2.,
        max_candidates=8,max_branch_attempts=8,max_branch_attempts_per_candidate=4,
        clock=lambda:clock.now)
    result=planner.prepare(context.identity,context.start_joints,(candidate,),
        search_context=context,budget_s=context.deadline-clock.now)
    assert result.status=='PLAN_READY',result.trace
    assert result.plan is not None and result.candidate is not None
    assert result.carry_constraint_spans
    assert result.carry_constraint_spans[0].start==result.plan.legs[3].knots[0].positions
    assert result.carry_constraint_spans[-1].end==result.plan.legs[3].knots[-1].positions
    assert not any(row[0]=='candidate_work_failed' for row in result.trace)
