from luggage_msgs.srv import PrepareJointOperationV2
from luggage_planning.joint_operation.preparation_profile import PreparationBudget
from test_search_coverage import coverage_case
from test_joint_operation_planner import ports


def test_default_native_cap_unchanged_and_expanded_limit_reaches_later_candidates():
    assert ports()[-1].max_candidates == 16
    request,_,inputs,owner,local = coverage_case(native_cap=64)
    request.candidate_limit=32
    request.budget_s=1200.
    owner.budget=PreparationBudget(1200.)
    owner.planner.max_branch_attempts=32
    result=owner.prepare(request,PrepareJointOperationV2.Response(),inputs,
                         deadline=1210.,revalidate=lambda *args:True)
    assert result.reason == 'SEARCH_INCOMPLETE'
    assert 16 < len(local) <= 64
    assert 8 < len(set(local)) <= 32
