"""Reproduce the archived action-budget refusal; preserve exact input hashes."""
import hashlib
import json
from pathlib import Path
from rclpy.serialization import deserialize_message
from luggage_msgs.action import ExecutePickupViewV2, ExecuteJointOperationV2

root = Path(__file__).resolve().parents[1]
run = root/'evaluation/original3'
goal_file = run/'driver/0543_pickup_extra_view_goal.cdr'
goal = deserialize_message(goal_file.read_bytes(), ExecutePickupViewV2.Goal)
launch = json.loads((run/'runtime/launch.json').read_text())
limit = float(launch['resolved']['operation_execution_budget_s'])
previous = []
for path in sorted((run/'driver').glob('*execute_result.cdr')):
    result = deserialize_message(path.read_bytes(), ExecuteJointOperationV2.Result)
    previous.append(dict(file=path.name, success=result.success, reason=result.reason,
                         motion_terminal=result.motion_terminal, may_have_payload=result.may_have_payload))
out = dict(goal_sha256=hashlib.sha256(goal_file.read_bytes()).hexdigest(),
           requested_s=goal.budget_s, total_recovery_s=goal.total_recovery_budget_s,
           runtime_limit_s=limit, budget_admissible=0 < goal.budget_s <= limit,
           previous=previous, journal=json.loads((run/'runtime/operation_state.json').read_text()))
assert not out['budget_admissible']
assert all(x['success'] and x['motion_terminal'] and not x['may_have_payload'] for x in previous)
(Path(__file__).parent/'budget_provenance.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
