"""Audit each measured simulation cycle against its C++ draft and controller records.

Evidence is indexed per box by request id and plan digest. A single-box archive
audits exactly as before; multi-request archives audit every cycle and reject
reused CDRs, missing boxes, name collisions, foreign certificates, swapped
policies, stale maps and skipped returns.
"""
import argparse
from dataclasses import asdict
import gzip
import json
from pathlib import Path
import re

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


PASS_OUTCOMES = {'FULL_CYCLE_PASS': 1, 'TWO_BOX_PASS': 2, 'THREE_BOX_PASS': 3}
PREPARE_REQUEST_RE = re.compile(r'_prepare_request\.cdr$')
PREPARE_RESPONSE_RE = re.compile(r'_prepare_response\.cdr$')
EXECUTE_GOAL_RE = re.compile(r'_execute(_retry_\d+)?_goal\.cdr$')
EXECUTE_RESULT_RE = re.compile(r'_execute(_retry_\d+)?_result\.cdr$')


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


def index_certificates(prepare_root, expected):
    pending = None
    seen = set()
    pairs = {}
    for line in (prepare_root/'boundaries.jsonl').read_text().splitlines():
        entry = json.loads(line)
        kind = entry['boundary']
        if kind not in ('certification_request', 'certification_response'):
            continue
        stored = (prepare_root/entry['file']).read_bytes()
        raw = gzip.decompress(stored) if entry['encoding'] == 'gzip' else stored
        require(sha256(stored) == entry['stored_sha256'] and sha256(raw) == entry['sha256'],
                'CERTIFICATE_CAPTURE')
        if kind == 'certification_request':
            require(raw not in seen, 'CERTIFICATE_REUSE')
            require(pending is None, 'MISSING_NATIVE_CERTIFICATE')
            seen.add(raw)
            pending = raw
            continue
        require(pending is not None, 'MISSING_CERTIFICATION_REQUEST')
        pairs[sha256(pending + raw)] = (pending, raw)
        pending = None
    require(pending is None, 'UNBOUND_CERTIFICATE' if len(pairs) >= expected else 'MISSING_NATIVE_CERTIFICATE')
    return pairs


def verify_certificate(issued, pairs):
    matched = pairs.pop(issued.certificate_id, None)
    require(matched is not None, 'MISSING_NATIVE_CERTIFICATE')
    query = deserialize_message(matched[0], ValidateRouteV2.Request)
    receipt = deserialize_message(matched[1], ValidateRouteV2.Response)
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


def load_cdr(path, record, schema):
    raw = path.read_bytes()
    require(sha256(raw) == record['sha256'], 'CDR_DIGEST_'+path.name)
    return deserialize_message(raw, schema)


def ordered_records(report, pattern):
    return [row for row in report['records'] if pattern.search(row['file'])]


def index_cycles(root, report, expected):
    """Pair prepare/execute CDRs in record order and bind each to its cycle."""
    driver = root/'driver'
    requests = ordered_records(report, PREPARE_REQUEST_RE)
    responses = ordered_records(report, PREPARE_RESPONSE_RE)
    require(len(requests) == len(responses), 'PREPARE_PAIR_COUNT')
    goals = ordered_records(report, EXECUTE_GOAL_RE)
    results = ordered_records(report, EXECUTE_RESULT_RE)
    require(len(goals) == len(results), 'EXECUTE_PAIR_COUNT')
    pairs = [dict(goal=load_cdr(driver/row['file'], row, ExecuteJointOperationV2.Goal),
                  result=load_cdr(driver/result_row['file'], result_row,
                                  ExecuteJointOperationV2.Impl.GetResultService.Response),
                  goal_file=row['file'], result_file=result_row['file'])
             for row, result_row in zip(goals, results)]
    cycles = report['cycles']
    require(len(cycles) == expected == len(report['completed_boxes']), 'BOX_COUNT')
    by_request = {}
    for request_row, response_row in zip(requests, responses):
        attempt = dict(
            request=load_cdr(driver/request_row['file'], request_row, PrepareJointOperationV2.Request),
            response=load_cdr(driver/response_row['file'], response_row, PrepareJointOperationV2.Response),
            request_file=request_row['file'], response_file=response_row['file'])
        require(attempt['request'].request_id not in by_request,
                'CDR_REUSE:'+attempt['request'].request_id)
        by_request[attempt['request'].request_id] = attempt
    bound = []
    for position, cycle in enumerate(cycles):
        require(cycle['index'] == position + 1, 'BOX_SEQUENCE')
        rid = cycle.get('request_id')
        require(rid in by_request, 'MISSING_BOX_PREPARE:%d' % cycle['index'])
        attempt = by_request.pop(rid)
        recorded = cycle.get('prepare_records')
        if recorded:
            require({attempt['request_file'], attempt['response_file']} <= set(recorded),
                    'RECORD_INDEX_MISMATCH:%d' % cycle['index'])
        attempt['cycle'] = cycle
        bound.append(attempt)
    require(not by_request, 'UNBOUND_PREPARE')
    by_digest = {}
    for pair in pairs:
        digest = pair['goal'].plan.plan_digest
        require(digest not in by_digest, 'CDR_REUSE:'+digest)
        by_digest[digest] = pair
    for attempt in bound:
        digest = attempt['cycle']['plan_digest']
        require(digest in by_digest, 'MISSING_BOX_EXECUTE:%d' % attempt['cycle']['index'])
        pair = by_digest.pop(digest)
        require(pair['goal'].plan.request_id == attempt['request'].request_id, 'EXECUTION_HANDOFF')
        recorded = attempt['cycle'].get('execute_records')
        if recorded:
            require({pair['goal_file'], pair['result_file']} <= set(recorded),
                    'RECORD_INDEX_MISMATCH:%d' % attempt['cycle']['index'])
        attempt['execute'] = pair
    require(not by_digest, 'UNBOUND_EXECUTE')
    return bound


def latest_transaction(journal, count):
    """The journal retains one preceding publication, which may belong to the same box."""
    current = journal.get('cargo_transaction')
    require(isinstance(current, dict), 'CARGO_JOURNAL_CHAIN')
    if count > 1:
        require(isinstance(current.get('prior_transaction'), dict), 'CARGO_JOURNAL_CHAIN')
    return current


def check_box_sequence(boxes):
    """Every box decides on a map at least as fresh as the previous commit."""
    epoch = None
    previous_final = None
    for box in boxes:
        final = box['final_source']
        if epoch is None:
            epoch = final.epoch
        require(final.epoch == epoch, 'STALE_MAP_EPOCH')
        if previous_final is not None:
            require(box['plan'].map_revision > previous_final.map_revision, 'STALE_MAP')
        require(final.map_revision > box['plan'].map_revision, 'STALE_MAP')
        previous_final = final


def prior_box_commit(execution, plan, final, transition, release):
    """The journal retains the last box. Bind earlier boxes to their own immutable OCC readback."""
    from uld_occ_observer.srv import ReadCargoGeometry
    from luggage_mapping.observer import identity_record

    manifest = json.loads((execution/'manifest.json').read_bytes())
    require(manifest['phase'] == 'COMPLETE' and not manifest['may_have_payload']
            and not manifest['motion_owned'], 'CARGO_TERMINAL')
    reads = [r for r in manifest['records'] if r['file'].endswith('_read_cargo_geometry_response.gz')]
    require(reads, 'MISSING_CARGO_READBACK:'+plan.request_id)
    record = reads[-1]
    stored = (execution/record['file']).read_bytes()
    raw = gzip.decompress(stored)
    require(sha256(stored) == record['stored_sha256'] and sha256(raw) == record['sha256'],
            'CARGO_READBACK_DIGEST')
    page = deserialize_message(raw, ReadCargoGeometry.Response)
    require(page.status == 'OK' and page.validity.state == 'VALID'
            and page.validity.generation == final.validity_generation
            and all(str(value) == str(getattr(final, name))
                    for name, value in identity_record(page.identity).items()), 'CARGO_READBACK_SOURCE')
    authorities = [json.loads(item) for item in page.geometry_json]
    require(authorities.count(transition['authority']) == 1
            and transition['event_id'] == plan.plan_digest + ':' + transition['phase'],
            'CARGO_READBACK_BINDING')
    published = OperationMapSource(**release['baseline_source'])
    require(transition['map_revision'] <= published.map_revision
            and OperationMapSource(**release['observed_source']) == final, 'CARGO_RELEASE_SOURCE')
    return PlacedGeometry.from_record(transition['authority']), published


def verify_ratios(launch, ids, inputs, top, directory):
    """Bind both gates to the request, the C++ input and the Python recheck."""
    if ('operation_ratios_sha256' not in launch and 'operation_ratios_sha256' not in ids
            and 'post_place_min_coverage_ratio' not in launch.get('resolved', {})):
        return
    from luggage_description.operation_ratios import replay_ratios
    from luggage_planning.joint_operation.admission_replay import read_object
    ratios = replay_ratios(launch)
    require(ids.get('operation_ratios_sha256') == ratios.digest
            and inputs['geometry']['min_support_ratio'] == ratios.min_support_ratio
            and top['min_observed_ratio'] == ratios.post_place_min_coverage_ratio,
            'OPERATION_RATIO_BINDING')
    branches = [json.loads(row) for row in (directory/'branches.jsonl').read_text().splitlines()]
    require(any(row['accepted'] for row in branches), 'MISSING_ACCEPTED_ADMISSION')
    for row in branches:
        record = read_object(directory, row['replay_sha256'])
        require(record['request_id'] == ids['operation']['request_id']
                and record['expected']['accepted'] == row['accepted']
                and record['inputs']['solver_params']['min_support_ratio'] == ratios.min_support_ratio,
                'ADMISSION_RATIO_BINDING')


def audit_box(driver, runtime, launch, report, attempt, transaction, cert_state):
    cycle = attempt['cycle']
    request, response = attempt['request'], attempt['response']
    pair = attempt['execute']
    require(response.success, response.reason)
    plan = response.plan
    folder = runtime/'prepare'/'cpp'/sha256(request.request_id.encode())
    require(folder.is_dir(), 'MISSING_BOX_EVIDENCE:%d' % cycle['index'])
    def read(folder, name):
        return json.loads((folder/name).read_bytes())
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
    samples = verify_certificate(issued, cert_state)
    require(pair['goal'].plan == plan, 'EXECUTION_HANDOFF')
    execution = single(runtime/'execution', '*_'+plan.plan_digest[:16])
    def events(name):
        return [json.loads(gzip.decompress(f.read_bytes())) for f in sorted(execution.glob('*_'+name+'.json.gz'))]
    inputs = read(folder, 'input.json')
    verify_vertical_binding(launch, inputs, result, issued, events)
    stages = events('stage')
    require(stages and stages[0]['stage'] == 'ADMITTING_PREPARED_PLAN' and
            all(s['plan_digest'] == plan.plan_digest for s in stages[1:]), 'FOREIGN_PLAN')
    outcomes = events('strict_motion_outcome')
    require([s['index'] for s in outcomes if s['success'] and s['terminal']] == list(range(6)), 'MOTION')
    action = pair['result']
    result = action.result
    require(action.status == 4 and result.success and result.motion_terminal and
            not result.may_have_payload and result.outcome == 'COMPLETE', 'EXECUTION_RESULT')
    final = map_source_from_message(result.final_map_source)
    transition = events('cargo_geometry_transition')[-1]
    if cycle['index'] == len(report['cycles']):
        cargo = PlacedGeometry.from_record(transaction['authority'])
        published = OperationMapSource(**transaction['source'])
        require(transaction['stage'] == 'scene_verified' and transaction['outcome'] == 'matched'
                and transaction['controller_terminal'] and transaction['operation_id'] == plan.plan_digest
                and cargo.state_digest() == transaction['state_digest'], 'CARGO_COMMIT')
    else:
        cargo, published = prior_box_commit(execution, plan, final, transition,
                                             events('released_geometry_evidence')[-1])
    require_source_progress(OperationMapSource(**source), published)
    require_source_progress(published, final)
    require(cargo.geometry.object_id == 'joint-operation-placed:'+plan.plan_digest and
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
    require(transition['state_digest'] == cargo.state_digest() and
            plan.map_revision < transition['map_revision'] <= final.map_revision, 'MAP_COMMIT')
    coverage = events('explore_coverage') or events('observed_release')
    top = coverage[-1]
    # A final allowed view can be accepted after the last ranking iteration.
    # Bind its coverage to the actual committed source and acquisition time.
    if runtime.name == 'operation' and events('explore_side_completion'):
        completion, = events('explore_side_completion')
        require(completion['top_accepted'] and completion['exit_reason'] == 'TOP_ACCEPTED_FRESH'
                and completion['completion_policy'] == 'top_fresh'
                and OperationMapSource(**completion['source']) == final
                and completion['last_integrated_stamp_ns'] == final.last_integrated_stamp_ns
                and final.last_integrated_stamp_ns >= completion['settled_stamp_ns'],
                'NEWTON_TOP_SOURCE')
        top = completion['coverage']
        require(top['min_observed_ratio'] >= .6 and
                top['observed_ratio'] == top['matched_columns'] / top['expected_columns'],
                'NEWTON_TOP_COUNTS')
    verify_ratios(launch, ids, inputs, top, runtime/'prepare'/'admission'/folder.name)
    require(top['accepted'] and top['observed_ratio'] >= top['min_observed_ratio'] and
            final.last_integrated_stamp_ns > events('observed_release')[-1]['release_stamp_ns'], 'FRESH_TOP')
    completed, = [row for row in report['completed_boxes'] if row['index'] == cycle['index']]
    require(completed['success'] and completed['plan_digest'] == plan.plan_digest and
            completed['map_revision'] == final.map_revision and completed['map_epoch'] == final.epoch, 'FINAL_MAP')
    require('box_receipt' in cycle, 'MISSING_BOX_RECEIPT:%d:%s' % (cycle['index'], plan.request_id))
    receipt = cycle['box_receipt']
    require(cycle['request_id'] == plan.request_id and receipt['receipt_id'] == plan.plan_digest and
            receipt['disposition'] == 'LOADED' and receipt['reason'] == 'FULL_CYCLE_CONFIRMED' and
            all(receipt[k] for k in ('physical_placed', 'withdrawal_confirmed', 'observation_confirmed',
                                     'motion_terminal', 'empty_confirmed')) and
            tuple(receipt['measured_dimensions']) == cargo.geometry.nominal_dimensions_wdh, 'BOX_RECEIPT')
    stage_name = cycle.get('prefix', '') + 'return_pick_ready'
    require(any(s['stage'] == stage_name and s['outcome'] == 'pass' for s in report['stages']),
            'RETURN_SKIPPED:%d' % cycle['index'])
    return dict(request=plan.request_id, plan=plan.plan_digest, revision=plan.map_revision,
                top_ratio=top['observed_ratio'], commit_revision=transition['map_revision'],
                final_revision=final.map_revision, cargo_phase=cargo.geometry.phase,
                certificate=plan.certificate_id, certified_samples=samples, elapsed_s=response.elapsed_s,
                stages=[s['stage'] for s in stages], legs=[leg.name for leg in legs]), final, plan


def verify_newton_cycle(world, attempt, manifest=None):
    """Bind one production request to its measured exposure and physical switches."""
    from luggage_msgs.msg import SuctionTopDomainV2

    driver = world / 'operation/driver'
    hello = json.loads((world / 'hello.json').read_bytes())
    if manifest is not None and ('newton_assets_sha256' in manifest or 'assets_sha256' in hello
                                 or manifest.get('asset_schema')):
        from luggage_newton.assets import verify_recorded_release
        verify_recorded_release(manifest, hello)
    identity = attempt['cycle']['pickup_identity']
    arrival = {'model_name': identity['model_name'], 'generation': identity['expected_generation']}
    request = attempt['request']
    require(identity['model_name'] and
            identity['expected_generation'] == request.generation == arrival['generation'],
            'NEWTON_ARRIVAL')
    domains = []
    for path in driver.glob('[0-9]*[0-9]_top_domain.cdr'):
        domain = deserialize_message(path.read_bytes(), SuctionTopDomainV2)
        if (domain.valid and domain.generation == request.generation
                and domain.domain_sha256 == request.observation_id
                and domain.header == request.detection.header):
            domains.append(domain)
    require(len(domains) == 1 and domains[0].instance_id == arrival['model_name'], 'NEWTON_DOMAIN')
    domain = domains[0]
    stamp = domain.header.stamp.sec * 10**9 + domain.header.stamp.nanosec
    if (manifest or {}).get('size_source') == 'simulation_truth':
        from luggage_newton.truth_pickup import verify_sample
        frames = [verify_sample(world, request, domain, arrival, hello)]
    else:
        receipts = [json.loads(p.read_bytes()) for p in driver.glob('*_pickup_acquisition_receipt.cdr')]
        selected_receipts = [a for a in receipts if a['acquisition_stamp_ns'] == stamp]
        require(len(selected_receipts) == 1 and selected_receipts[0]['selected_acquisition_complete'],
                'NEWTON_ACQUISITION')
        pickups = [json.loads(p.read_bytes()) for p in (world / 'pickup').glob('*/manifest.json')]
        selected = [p for p in pickups if p['success'] and p['rgb_stamp_ns'] == stamp]
        require(len(selected) == 1 and selected[0]['instance_id'] == domain.instance_id
                and selected[0]['generation'] == domain.generation
                and selected[0]['source_lower_bound_ns'] < stamp == selected[0]['depth_stamp_ns'],
                'NEWTON_EXPOSURE')
        with (world / 'camera.jsonl').open() as stream:
            frames = [r for r in map(json.loads, stream) if r['exposure_ns'] == stamp]
        require(len(frames) == 1 and frames[0]['arrival'] == arrival
                and frames[0]['epoch'] == hello['epoch'], 'NEWTON_FRAME')
    with (world / 'vacuum.jsonl').open() as stream:
        events = [e for e in map(json.loads, stream) if e['switch']['arrival'] == arrival]
    require([(e['before_mask'], e['switch']['operation'], e['mask']) for e in events] ==
            [('empty', 'attach', 'held'), ('held', 'release', 'empty')]
            and events[0]['gate'] == 'ok'
            and all(e['switch']['epoch'] == hello['epoch']
                    and e['switch']['seq'] == e['seq'] for e in events)
            and frames[0]['seq'] < events[0]['seq'] < events[1]['seq'], 'NEWTON_VACUUM')
    with (world / 'lidar_frames.jsonl').open() as stream:
        scans = [r['header_ns'] for r in map(json.loads, stream)
                 if r['kind'] == 'frame' and r['epoch'] == hello['epoch']]
    require(scans and scans[0] < stamp < events[1]['switch']['sim_ns'] < scans[-1]
            and all(a < b for a, b in zip(scans, scans[1:])), 'NEWTON_LIDAR')


def audit(root, *, newton_eval_assets=None):
    def read(folder, name):
        return json.loads((folder/name).read_bytes())

    manifest = read(root, 'manifest.json')
    from simulation_verdict import STEP_ENGINES
    stepped = manifest.get('engine') in STEP_ENGINES
    evaluation = newton_eval_assets is not None
    expected_source = 'measured'
    if stepped and manifest.get('size_source') == 'simulation_truth':
        require(not evaluation, 'CONFLICTING_PICKUP_SOURCES')
        expected_source = 'simulation_truth'
    if evaluation:
        require(manifest.get('engine') == 'newton', 'NEWTON_EVAL_REQUIRED')
    if evaluation or (not stepped and manifest.get('run_id') and manifest.get('size_source') == 'eval_perfect_geometry'):
        from luggage_perception.declared_size import INPUT_SOURCE
        expected_source = INPUT_SOURCE
    suffix = '_DECLARED_SIZE' if evaluation else ''
    if stepped:
        require(manifest.get('size_source', 'measured') == expected_source, 'NEWTON_EVAL_SIZE')
        require(manifest.get('sensors') == 'both' and manifest.get('start_authorized') is True,
                'NEWTON_OPERATION')
        if manifest.get('run_id'):
            require(manifest['driver']['exit_code'] == 0 and manifest['driver']['wait_stop_reason'] == 'client_exit',
                    'DRIVER_INCOMPLETE')
        else:
            require(manifest.get('operation', {}).get('verdict') == 'FULL_CYCLE_PASS' + suffix,
                    'NEWTON_OPERATION')
    runtime = root/('operation' if stepped else 'runtime')
    records = runtime if stepped else root
    driver = records/'driver'
    report = read(driver, 'manifest.json')
    launch = read(runtime, 'launch.json')
    config = launch['resolved']
    if stepped:
        require(str(config.get('eval_declared_size', 'false')).lower() == str(evaluation).lower()
                and report.get('size_source') == expected_source, 'NEWTON_EVAL_SIZE')
    require(str(config['operation_cpp_decision']).lower() == 'true' and
            config['occupancy_backend'] == 'observer', 'PROFILE')
    expected = PASS_OUTCOMES.get(report['outcome'])
    if stepped:
        count = manifest.get('box_count', 1)
        require(type(count) is int and 1 <= count <= 6, 'BOX_COUNT')
        if report['outcome'] == 'BOX_LIMIT_REACHED' and count >= 3:
            require(report.get('stop_classification') == 'experiment_limit', 'RUN_OUTCOME')
            expected = count
        require(expected == count, 'BOX_COUNT')
    require(expected is not None, 'RUN_OUTCOME')
    if not manifest.get('run_id'):
        require(manifest['outcome'] == report['outcome'] + suffix, 'RUN_OUTCOME')
    cert_state = index_certificates(runtime/'prepare', expected)
    attempts = index_cycles(records, report, expected)
    if stepped:
        if evaluation:
            require(len(attempts) == 1, 'NEWTON_SINGLE_BOX')
        for attempt in attempts:
            verify_newton_cycle(root, attempt, manifest)
    journal = read(runtime, 'operation_state.json')
    require(journal['active'] is None, 'CARGO_COMMIT')
    transaction = latest_transaction(journal, len(attempts))
    audited = []
    summaries = []
    for attempt in attempts:
        summary, final, plan = audit_box(driver, runtime, launch, report, attempt,
                                         transaction, cert_state)
        summaries.append((summary, attempt['cycle']['index']))
        audited.append(dict(summary=summary, final_source=final, plan=plan))
    check_box_sequence(audited)
    require(not cert_state, 'UNBOUND_CERTIFICATE')
    require(report['size_source'] == expected_source and manifest['capture_complete'] and
            not manifest['residuals_after'], 'FULL_CYCLE')
    if evaluation:
        from newton_v1_check import verify_evaluation
        checks = verify_evaluation(root, newton_eval_assets, manifest, launch, attempts[0]['request'])
        return dict(summaries[0][0], outcome=manifest['outcome'], size_source=expected_source, **checks)
    if len(summaries) == 1:
        return summaries[0][0]
    return {'outcome': report['outcome'],
            'boxes': [dict(summary, index=index) for summary, index in summaries]}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--newton-eval-assets', type=Path,
                        help='Audit only a Newton declared-size cycle against its pinned physics assets')
    parser.add_argument('--stats', action='store_true',
                        help='report total audit time and peak memory on stderr')
    args = parser.parse_args()
    import resource
    import sys
    import time
    began = time.monotonic()
    result = audit(args.root, newton_eval_assets=args.newton_eval_assets)
    if args.stats:
        print('audit_s=%.3f peak_rss_kib=%d' % (
            time.monotonic() - began,
            resource.getrusage(resource.RUSAGE_SELF).ru_maxrss), file=sys.stderr)
    print(json.dumps(result, indent=2))
