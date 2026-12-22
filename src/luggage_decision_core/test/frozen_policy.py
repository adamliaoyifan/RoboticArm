"""Replay archived adaptive scenes under the installed policy without changing the search."""
from luggage_decision_tools.live import policy_fields
from luggage_planning.joint_operation.vertical_policy import load_policy


def with_current_drop_policy(request):
    fields = policy_fields(load_policy())
    vertical = fields['vertical_policy'].copy()
    vertical.pop('max_combined_release_drop_m')
    assert request['vertical_policy'] == vertical
    assert request['tool_arm_planning_margin_m'] == fields['tool_arm_planning_margin_m']
    return dict(request, **fields)
