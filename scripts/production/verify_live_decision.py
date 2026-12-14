"""Audit one measured simulation cycle against its C++ draft and controller records."""
import argparse
from dataclasses import asdict
import gzip
import json
from pathlib import Path

from rclpy.serialization import deserialize_message
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
from luggage_mapping.source import OperationMapSource, map_source_from_message
from luggage_planning.joint_operation.preparation_refresh import require_source_progress
from luggage_planning.placement_prior.contracts import Transform
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import PrepareJointOperationV2, ValidateRouteV2
from luggage_decision_tools.live import checked_route, same_pose, route_legs, check_binding
from luggage_decision_tools.evidence import sha256
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OperationIdentity


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def verify_vertical_binding(launch, data, result, issued, events):
    """Bind launch receipt, kernel choice, issued box poses and execution record."""
    from luggage_decision_tools.live import policy_fields, selected_vertical
    from luggage_planning.joint_operation.vertical_policy import parse_policy
    receipt = launch.get('vertical_policy')
    applied = events('vertical_selection')
    if not receipt or receipt['vertical']['mode'] == 'legacy':
        require('vertical_policy' not in data and 'chosen_vertical' not in result['selected']
                and not applied, 'UNEXPECTED_VERTICAL_CHOICE')
        return None
    policy = parse_policy({key: receipt[key] for key in ('version', 'vertical', 'collision')})
    require(policy.digest == receipt['digest'] and all(data.get(k) == v
            for k, v in policy_fields(policy).items()), 'VERTICAL_INPUT_MISMATCH')
    choice = selected_vertical(policy, result)
    require(applied == [asdict(choice)], 'VERTICAL_EXECUTION_MISMATCH')
    container = Transform(**data['geometry']['world_from_container'])
    choice.check_release(container, issued.world_from_settled_box, issued.world_from_place_box)
    return asdict(choice)


def single(folder, pattern):
    files = list(folder.glob(pattern))
    require(len(files) == 1, f'Expected one {pattern}, found {len(files)}')
    return files[0]


def verify_certificate(folder, issued):
    """The certificate binds original CDR bytes, including middleware padding."""
    pending = None
    for line in (folder/'boundaries.jsonl').read_text().splitlines():
        entry = json.loads(line)
        kind = entry['boundary']
        if kind not in ('certification_request', 'certification_response'):
            continue
        stored = (folder/entry['file']).read_bytes()
        raw = gzip.decompress(stored) if entry['encoding'] == 'gzip' else stored
        require(sha256(stored) == entry['stored_sha256'] and sha256(raw) == entry['sha256'],
                'CERTIFICATE_CAPTURE')
        if kind == 'certification_request':
            pending = raw
            continue
        require(pending is not None, 'MISSING_CERTIFICATION_REQUEST')
        if sha256(pending + raw) != issued.certificate_id:
            pending = None
            continue
        query = deserialize_message(pending, ValidateRouteV2.Request)
        receipt = deserialize_message(raw, ValidateRouteV2.Response)
        identity = issued.identity
        require(query.request_id.startswith(identity.request_id + ':cert:rpc:') and
                receipt.request_id == query.request_id and query.scene_revision == identity.scene_revision and
                receipt.model_sha256 == identity.model_sha256 and receipt.scene_digest == query.scene_digest and
                receipt.route_digest == query.route_digest and receipt.result == 0 and receipt.all_valid and
                len(receipt.leg_results) == len(issued.legs), 'CERTIFICATE_IDENTITY')
        query.request_id = identity.request_id
        require(route_legs(query, identity) == issued.legs, 'CERTIFIED_KNOTS')
        for leg, result in zip(query.legs, receipt.leg_results):
            require(leg.edge_id == result.edge_id and result.valid and not result.reason and
                    result.first_invalid_sample == result.n_samples == leg.n_samples and leg.n_samples > 0,
                    'CERTIFIED_SAMPLES')
        return sum(leg.n_samples for leg in query.legs)
    raise ValueError('MISSING_NATIVE_CERTIFICATE')


def audit(root):
    driver = root/'driver'
    runtime = root/'runtime'
    def read(folder, name):
        return json.loads((folder/name).read_bytes())

    def message(name, schema):
        path = single(driver, '*_'+name+'.cdr')
        raw = path.read_bytes()
        record, = [x for x in report['records'] if x['file'] == path.name]
        require(sha256(raw) == record['sha256'], 'CDR_DIGEST_'+name)
        return deserialize_message(raw, schema)

    report = read(driver, 'manifest.json')
    launch = read(runtime, 'launch.json')
    config = launch['resolved']
    require(str(config['operation_cpp_decision']).lower() == 'true' and
            config['occupancy_backend'] == 'observer', 'PROFILE')
    request = message('prepare_request', PrepareJointOperationV2.Request)
    response = message('prepare_response', PrepareJointOperationV2.Response)
    require(response.success, response.reason)
    plan = response.plan
    folder = runtime/'prepare'/'cpp'/sha256(request.request_id.encode())
    ids = read(folder, 'identity.json')
    original = OperationIdentity(**ids['operation'])
    source = ids['source']
    require(original.request_id == plan.request_id == request.request_id and
            original.observation_id == plan.observation_id == request.observation_id and
            original.model_sha256 == launch['model_sha256'] == plan.model_sha256 and
            original.scene_revision == launch['scene_revision'] == source['scene_revision'] == plan.scene_revision and
            original.geometry_hash == plan.geometry_hash == request.geometry_hash == source['geometry_hash'] and
            original.map_revision == source['map_revision'] == request.expected_map_revision and
            source['producer'] == 'observer' and source['epoch'] == request.expected_map_epoch, 'WORLD_BINDING')
    current = OperationIdentity(**{k:getattr(plan,k) for k in asdict(original)})
    issued = operation_plan_from_message(plan, current, plan.plan_digest)
    result = read(folder, 'result.json')
    scene = sha256((folder/'scene.cdr').read_bytes())
    legs = checked_route((folder/'draft.cdr').read_bytes(), result, original, scene)
    require(legs == issued.legs and result['complete'] and
            issued.candidate_id and issued.certificate_id, 'ISSUED_ROUTE_MISMATCH')
    check_binding(issued, result['selected'])
    samples = verify_certificate(runtime/'prepare', issued)
    goal = message('execute_goal', ExecuteJointOperationV2.Goal)
    require(goal.plan == plan, 'EXECUTION_HANDOFF')
    execution = single(runtime/'execution', '*_'+plan.plan_digest[:16])
    def events(name):
        return [json.loads(gzip.decompress(f.read_bytes())) for f in sorted(execution.glob('*_'+name+'.json.gz'))]
    verify_vertical_binding(launch, read(folder, 'input.json'), result, issued, events)
    stages = events('stage')
    require(stages and stages[0]['stage'] == 'ADMITTING_PREPARED_PLAN' and
            all(s['plan_digest'] == plan.plan_digest for s in stages[1:]), 'FOREIGN_PLAN')
    outcomes = events('strict_motion_outcome')
    require([s['index'] for s in outcomes if s['success'] and s['terminal']] == list(range(6)), 'MOTION')
    action = message('execute_result', ExecuteJointOperationV2.Impl.GetResultService.Response)
    result = action.result
    require(action.status == 4 and result.success and result.motion_terminal and
            not result.may_have_payload and result.outcome == 'COMPLETE', 'EXECUTION_RESULT')
    final = map_source_from_message(result.final_map_source)
    journal = read(runtime, 'operation_state.json')
    transaction = journal['cargo_transaction']
    cargo = PlacedGeometry.from_record(transaction['authority'])
    acquired = OperationMapSource(**source)
    published = OperationMapSource(**transaction['source'])
    require_source_progress(acquired, published)
    require_source_progress(published, final)
    require(journal['active'] is None and transaction['stage'] == 'scene_verified' and
            transaction['outcome'] == 'matched' and transaction['controller_terminal'] and
            transaction['operation_id'] == plan.plan_digest and
            cargo.state_digest() == transaction['state_digest'] and
            cargo.geometry.object_id == 'joint-operation-placed:'+plan.plan_digest and
            cargo.geometry.measurement_id == plan.observation_id and
            cargo.geometry.phase in ('placed_retained','settled') and
            cargo.frame_id == 'container_link' and final.map_revision > plan.map_revision, 'CARGO_COMMIT')
    container = Transform(transaction['container_translation'], transaction['container_quaternion_xyzw'])
    target = Transform(cargo.nominal_translation, cargo.nominal_quaternion_xyzw)
    # After contact the executor binds a measured attachment. Its FK at release
    # can differ from the nominal target used before pickup.
    admission = events('settled_box_admission')[-1]
    verdict = admission['verdict']
    require(verdict['accepted'] and verdict['nominal_target_matches'] and
            same_pose(Transform(**verdict['requested_slot']), issued.world_from_settled_box) and
            same_pose(container.compose(target), Transform(**verdict['bound_released_target'])) and
            admission['geometry_digest'] == cargo.geometry.measurement_geometry_digest, 'CARGO_POSE')
    transition = events('cargo_geometry_transition')[-1]
    require(transition['state_digest'] == cargo.state_digest() and
            plan.map_revision < transition['map_revision'] <= final.map_revision, 'MAP_COMMIT')
    coverage = events('explore_coverage') or events('observed_release')
    top = coverage[-1]
    require(top['accepted'] and top['observed_ratio'] >= top['min_observed_ratio'] and
            final.last_integrated_stamp_ns > events('observed_release')[-1]['release_stamp_ns'], 'FRESH_TOP')
    completed, = report['completed_boxes']
    require(completed['success'] and completed['plan_digest'] == plan.plan_digest and
            completed['map_revision'] == final.map_revision and completed['map_epoch'] == final.epoch, 'FINAL_MAP')
    cycle, = report['cycles']
    receipt = cycle['box_receipt']
    require(cycle['request_id'] == plan.request_id and receipt['receipt_id'] == plan.plan_digest and
            receipt['disposition'] == 'LOADED' and receipt['reason'] == 'FULL_CYCLE_CONFIRMED' and
            all(receipt[k] for k in ('physical_placed', 'withdrawal_confirmed', 'observation_confirmed',
                                     'motion_terminal', 'empty_confirmed')) and
            tuple(receipt['measured_dimensions']) == cargo.geometry.nominal_dimensions_wdh, 'BOX_RECEIPT')
    manifest = read(root, 'manifest.json')
    require(report['size_source'] == 'measured' and len(report['completed_boxes']) == 1 and
            manifest['capture_complete'] and not manifest['residuals_after'] and
            manifest['outcome'] == report['outcome'] == 'FULL_CYCLE_PASS' and
            any(s['stage']=='return_pick_ready' and s['outcome']=='pass' for s in report['stages']), 'FULL_CYCLE')
    return dict(request=plan.request_id, plan=plan.plan_digest, revision=plan.map_revision,
                top_ratio=top['observed_ratio'], commit_revision=transition['map_revision'],
                final_revision=final.map_revision, cargo_phase=cargo.geometry.phase,
                certificate=plan.certificate_id, certified_samples=samples, elapsed_s=response.elapsed_s,
                stages=[s['stage'] for s in stages], legs=[leg.name for leg in legs])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    print(json.dumps(audit(parser.parse_args().root), indent=2))
