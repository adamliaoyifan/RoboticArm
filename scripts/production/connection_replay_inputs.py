"""Freeze exact historical native connector inputs, without filling missing data.

Run through production/run.sh. Include every failed call and at least five
distinct successful inputs per available class. Original call identities remain
in the index; payloads are stored once by their original byte hash. This tool
does not qualify the workload or run a planner.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def query_identity(request, scene):
    """Count distinct consumed fields, without counting arbitrary CDR padding."""
    from luggage_planning.joint_operation.search_keys import input_key
    return input_key('connection-replay-input-v1', request.model_sha256, scene,
                     tuple(request.start_joints), tuple(request.goal_joints), request.path_constraints)


def boundary_bytes(folder, row):
    relative = Path(row['file'])
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('INVALID_BOUNDARY_PATH')
    if not (folder / relative).resolve().is_relative_to(folder.resolve()):
        raise ValueError('BOUNDARY_PATH_ESCAPES_CAPTURE')
    stored = (folder / relative).read_bytes()
    if digest(stored) != row['stored_sha256']:
        raise ValueError('STORED_BOUNDARY_HASH_MISMATCH')
    encoding = row['encoding']
    if encoding not in ('gzip', 'raw', 'cdr'):
        raise ValueError('UNKNOWN_BOUNDARY_ENCODING:' + encoding)
    raw = gzip.decompress(stored) if encoding == 'gzip' else stored
    if digest(raw) != row['sha256']:
        raise ValueError('RAW_BOUNDARY_HASH_MISMATCH')
    return raw


def freeze_run(run):
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Service, PrepareJointOperationV2
    from rclpy.serialization import deserialize_message
    from moveit_msgs.msg import PlanningScene

    runtime = run / 'runtime'
    urdf, srdf = (runtime / 'robot.urdf').read_bytes(), (runtime / 'robot.srdf').read_bytes()
    model_hash = digest(urdf + srdf)
    folder = runtime / 'prepare'
    journal = (folder / 'boundaries.jsonl').read_bytes()
    requests, responses, owner, owner_budget = [], {}, None, None
    for line in journal.splitlines():
        row = json.loads(line)
        if row['boundary'] == 'prepare_request':
            prepared = deserialize_message(boundary_bytes(folder, row), PrepareJointOperationV2.Request)
            owner, owner_budget = prepared.request_id, prepared.budget_s
            continue
        if row['boundary'] not in ('connection_request', 'connection_response'):
            continue
        raw = boundary_bytes(folder, row)
        if row['boundary'] == 'connection_response':
            response = deserialize_message(raw, Service.Response)
            if response.request_id in responses:
                raise ValueError('DUPLICATE_RESPONSE_ID:' + response.request_id)
            responses[response.request_id] = (raw, response)
        else:
            request = deserialize_message(raw, Service.Request)
            if request.model_sha256 != model_hash or digest(bytes(request.scene_cdr)) != request.scene_sha256:
                raise ValueError('INPUT_IDENTITY_MISMATCH:' + request.request_id)
            # No inference from an empty attached-object list alone: an align
            # query is not an actual unloaded post-place return.
            category = ('align' if request.request_id.endswith(':align') else
                        'carry' if ':carry:' in request.request_id else
                        'unloaded_postplace' if ':postplace_return:' in request.request_id else
                        'unclassified')
            scene = deserialize_message(bytes(request.scene_cdr), PlanningScene)
            if scene.is_diff or scene.robot_state.is_diff:
                raise ValueError('FULL_SCENE_REQUIRED')
            identity = query_identity(request, scene)
            requests.append(dict(request=request, raw=raw, category=category,
                                 input_identity=identity, source=str(folder/row['file']),
                                 owner_request_id=owner, owner_budget_s=owner_budget))
    ids = [item['request'].request_id for item in requests]
    if len(set(ids)) != len(ids):
        raise ValueError('DUPLICATE_REQUEST_ID')
    for item in requests:
        request = item['request']
        if request.request_id not in responses:
            raise ValueError('MISSING_ORIGINAL_RESPONSE:' + request.request_id)
        raw, response = responses[request.request_id]
        if (response.snapshot_id, response.model_sha256, response.scene_sha256) != (
                request.snapshot_id, request.model_sha256, request.scene_sha256):
            raise ValueError('RESPONSE_IDENTITY_MISMATCH')
        item.update(response=response, response_raw=raw)
    return dict(run=str(run), journal_sha256=digest(journal), model_sha256=model_hash,
                urdf=urdf, srdf=srdf, calls=requests)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, nargs='*', default=[])
    parser.add_argument('--postplace-runs', type=Path, nargs='*', default=[],
                        help='Explicitly derived joint-center queries; preserve original action bytes')
    parser.add_argument('--exploration-runs', type=Path, nargs='*', default=[],
                        help='Original native post-release view queries from closed execution captures')
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--minimum-per-class', type=int, default=5)
    args = parser.parse_args()
    if args.minimum_per_class < 5:
        parser.error('minimum per class must be at least five')
    if not args.runs and not args.postplace_runs and not args.exploration_runs:
        parser.error('at least one native or post-place input run is required')
    destination = args.evidence.resolve()
    destination.mkdir(parents=True, exist_ok=False)
    payloads = destination / 'payloads'
    payloads.mkdir()
    report = dict(schema='connection-replay-inputs-v1', selected=[], runs=[], errors=[],
                  class_gates={}, scope='exact inputs only; not replay or whole-plan certification')

    def store(raw, suffix):
        name = digest(raw) + suffix
        target = payloads/name
        if not target.exists():
            target.write_bytes(gzip.compress(raw, mtime=0))
        return 'payloads/' + name

    seen = {category: set() for category in ('align', 'carry', 'unloaded_postplace')}
    successful = {category: set() for category in seen}
    from connection_return_inputs import freeze_postplace
    from connection_exploration_inputs import freeze_exploration
    sources = [(run, freeze_run) for run in args.runs]
    sources += [(run, freeze_postplace) for run in args.postplace_runs]
    sources += [(run, freeze_exploration) for run in args.exploration_runs]
    for run, freeze in sources:
        try:
            frozen = freeze(run.resolve())
            from connection_model_resources import model_resources
            resources = model_resources(frozen['urdf'])
            urdf = store(frozen.pop('urdf'), '.urdf.gz')
            srdf = store(frozen.pop('srdf'), '.srdf.gz')
            calls = frozen.pop('calls')
            report['runs'].append(dict(**frozen, urdf=urdf, srdf=srdf,
                                      resources=resources, call_count=len(calls)))
            for call in calls:
                request, response, category = call['request'], call['response'], call['category']
                identities = seen.get(category)
                needed = category in successful and len(successful[category]) < args.minimum_per_class
                if needed or not response.success:
                    derivation = dict(call.get('derivation', {}))
                    for field in ('original_goal_raw', 'original_scene_response_raw'):
                        if field in derivation:
                            derivation[field.removesuffix('_raw')] = store(derivation.pop(field), '.source.cdr.gz')
                    report['selected'].append(dict(run=str(run.resolve()),
                        original_request_id=request.request_id, snapshot_id=request.snapshot_id,
                        input_identity=call['input_identity'], category=category,
                        request=store(call['raw'], '.request.cdr.gz'),
                        request_sha256=digest(call['raw']),
                        original_response=store(call['response_raw'], '.response.cdr.gz'),
                        original_success=response.success, original_complete=response.complete,
                        original_reason=response.reason, budget_s=request.budget_s,
                        owner_request_id=call.get('owner_request_id'), derivation=derivation,
                        owner_budget_s=call.get('owner_budget_s'),
                        original_response_type=call.get('original_response_type', 'luggage_msgs/srv/PlanSnapshotJointPathV2_Response'),
                        model_sha256=request.model_sha256, scene_sha256=request.scene_sha256,
                        source_request=call['source']))
                    if identities is not None:
                        identities.add(call['input_identity'])
                        if response.success:
                            successful[category].add(call['input_identity'])
        except Exception as error:
            report['errors'].append(dict(run=str(run), error=type(error).__name__+': '+str(error)))
    report['class_gates'] = {name: dict(distinct=len(values), minimum=args.minimum_per_class,
        outcome='pass' if len(values) >= args.minimum_per_class else 'not_evaluated')
        for name, values in seen.items()}
    report['capture_complete'] = not report['errors']
    report['workload_complete'] = report['capture_complete'] and all(
        value['outcome'] == 'pass' for value in report['class_gates'].values())
    (destination/'manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({key: report[key] for key in ('class_gates', 'errors', 'workload_complete')}))
    return int(not report['capture_complete'])


if __name__ == '__main__':
    raise SystemExit(main())
