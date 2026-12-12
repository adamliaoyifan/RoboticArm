"""Join captured admission and execution without treating either as a new command."""
import gzip
import json

from .archive import one, sha


def rejudge(inputs, store, identity, *, branch=None):
    from luggage_planning.joint_operation.admission_replay import read_object, replay_record

    def record(key):
        if len(key) != 64 or any(c not in '0123456789abcdef' for c in key):
            raise ValueError('INVALID_REPLAY_REFERENCE')
        inputs.read(store / (key + '.json.gz'))
        return read_object(store, key)

    row = record(identity)
    if branch and any(row[k] != branch[k] for k in ('branch_id', 'candidate_id', 'request_id', 'sequence')):
        raise ValueError('ADMISSION_BRANCH_MISMATCH')
    snapshot = record(row['snapshot_sha256'])
    result = replay_record(row, snapshot)
    if result['parity'] is not True:
        raise ValueError('ADMISSION_REPLAY_DIVERGED')
    return dict(store=str(store.relative_to(inputs.root)), replay_sha256=identity,
                snapshot_sha256=row['snapshot_sha256'], branch_id=row['branch_id'],
                request_id=row['request_id'], **result)


def newton(inputs, original):
    verdict = rejudge(inputs, inputs.root / 'admission', original['next']['replay_sha256'])
    if any(verdict[k] != original['next'][k] for k in ('accepted', 'reason')):
        raise ValueError('NEWTON_VERDICT_MISMATCH')
    return dict(action=original['action'], initial=original['views'][0]['content_sha256'],
                admission=verdict)


def _execution(inputs, branch):
    from luggage_msgs.action import ExecuteJointOperationV2
    from rclpy.serialization import deserialize_message
    matches = []
    for manifest in sorted((inputs.root / 'runtime/execution').glob('*/manifest.json')):
        records = inputs.json(manifest)['records']

        def decode(suffix):
            row = one((r for r in records if r['file'].endswith(suffix)), 'EXECUTION_RECORD')
            data = gzip.decompress(inputs.read(manifest.parent / row['file'], row['stored_sha256']))
            if sha(data) != row['sha256']:
                raise ValueError('EXECUTION_HASH_MISMATCH')
            return data

        goal = deserialize_message(decode('_execute_goal.gz'), ExecuteJointOperationV2.Goal)
        if goal.plan.request_id != branch['request_id']:
            continue
        if goal.plan.candidate_id != branch['branch_id'] or not goal.plan.certificate_id:
            raise ValueError('EXECUTION_BRANCH_MISMATCH')
        completion = json.loads(decode('_explore_side_completion.json.gz'))
        finished = deserialize_message(decode('_execute_result.gz'), ExecuteJointOperationV2.Result)
        coverage = completion['coverage']
        matches.append(dict(request_id=goal.plan.request_id, candidate_id=goal.plan.candidate_id,
            certificate_id=goal.plan.certificate_id, plan_digest=goal.plan.plan_digest,
            success=finished.success, outcome=finished.outcome, reason=finished.reason,
            exit_reason=completion['exit_reason'], top_accepted=completion['top_accepted'],
            coverage={k: coverage[k] for k in ('matched_columns', 'expected_columns', 'min_observed_ratio')}))
    return one(matches, 'EXECUTION_FOR_REQUEST')


def gazebo(inputs):
    trace = inputs.json('driver/prepare_trace.json')
    candidate = one((r[1] for r in trace if r[0] == 'first_certificate_return'), 'CERTIFICATE')
    detail = one((r[2] for r in trace if r[:2] == ['bound_placement_admission', candidate]),
                 'BOUND_ADMISSION')
    rows = ((p.parent, row) for p in (inputs.root / 'runtime/prepare/admission').glob('*/branches.jsonl')
            for row in inputs.lines(p) if row['branch_id'] == candidate)
    store, branch = one(rows, 'ADMISSION_BRANCH')
    if (branch['replay_sha256'] != detail['replay_sha256']
            or store.name != sha(branch['request_id'].encode())):
        raise ValueError('ADMISSION_REFERENCE_MISMATCH')
    verdict = rejudge(inputs, store, branch['replay_sha256'], branch=branch)
    driver = inputs.json('driver/manifest.json')
    trigger = inputs.json('failure_snapshots.json')['trigger']
    execution = _execution(inputs, branch)
    if (not driver['reason'].endswith(execution['exit_reason'])
            or not trigger['reason'].endswith(execution['exit_reason'])):
        raise ValueError('EXECUTION_EXIT_MISMATCH')
    return dict(revision=inputs.json('manifest.json')['revision'], admission=verdict,
                execution=execution, outcome=driver['outcome'], trigger=trigger,
                pending_positions=[row[2]['pending_positions'] for row in trace if row[0] == 'position_batch'])
