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
FIRST_SCENE_GENERATION = 1
PREPARE_REQUEST_RE = re.compile(r'_prepare_request\.cdr$')
PREPARE_RESPONSE_RE = re.compile(r'_prepare_response\.cdr$')
EXECUTE_GOAL_RE = re.compile(r'_execute(_retry_\d+)?_goal\.cdr$')
EXECUTE_RESULT_RE = re.compile(r'_execute(_retry_\d+)?_result\.cdr$')


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _vertical_v1(document):
    """Reconstruct the pre-f58c67d84 digest and C++ fields without inventing a drop limit."""
    from types import SimpleNamespace
    from luggage_planning.joint_operation.vertical_policy import (
        CollisionPolicy, _collision_policy, _metre, _profile_row)

    vertical = document['vertical']
    require(isinstance(vertical, dict) and set(vertical) == {
        'mode', 'guide_family', 'release_gap_candidates_m', 'profiles'}, 'VERTICAL_POLICY_SCHEMA')
    collision = _collision_policy(document['collision'])
    gaps = vertical['release_gap_candidates_m']
    rows = vertical['profiles']
    require(isinstance(gaps, list) and len(gaps) <= 8 and isinstance(rows, list) and len(rows) <= 16,
            'VERTICAL_POLICY_SCHEMA')
    gaps = [_metre('release_gap_candidates_m', gap) for gap in gaps]
    profiles = [_profile_row('profiles', row) for row in rows]
    normalized = dict(vertical, release_gap_candidates_m=gaps, profiles=[asdict(p) for p in profiles])
    payload = dict(version=1, vertical=normalized, collision=asdict(collision))
    require(document == payload, 'VERTICAL_POLICY_SCHEMA')
    digest = sha256(json.dumps(payload, sort_keys=True, separators=(',', ':')).encode())
    if vertical['mode'] == 'legacy':
        require(vertical['guide_family'] == 'legacy' and gaps == [.05] and not profiles
                and collision == CollisionPolicy(.002, 0., 0.),
                'VERTICAL_POLICY_LEGACY_MODE_FIXED')
        return None, {}, digest
    require(vertical['mode'] == vertical['guide_family'] == 'adaptive'
            and len(gaps) >= 2 and len(set(gaps)) == len(gaps)
            and all(0 < gap <= .05 for gap in gaps), 'VERTICAL_POLICY_GAPS')
    require(profiles and len({p.name for p in profiles}) == len(profiles)
            and len({(p.crossing_above_settled_m, p.entry_above_release_m, p.retreat_above_release_m)
                     for p in profiles}) == len(profiles), 'VERTICAL_POLICY_PROFILES')
    for row in normalized['profiles']:
        row.pop('name')
    fields = dict(vertical_policy=normalized, policy_digest=digest,
                  tool_arm_planning_margin_m=collision.tool_arm_planning_margin_m)
    policy = SimpleNamespace(digest=digest, vertical=SimpleNamespace(
        release_gap_candidates_m=gaps, profiles=profiles))
    return policy, fields, digest


def _vertical_receipt(launch, placement):
    from luggage_decision_tools.live import policy_fields
    from luggage_planning.joint_operation.vertical_policy import parse_policy

    needs_v2 = launch.get('engine') == 'mujoco' or 'predicted_settlement_interval_m' in placement
    source = launch.get('resolved', {}).get('operation_vertical_policy_file')
    if 'vertical_policy' not in launch:
        require(not needs_v2 and not source, 'VERTICAL_POLICY_MISSING')
        return None, {}
    receipt = launch['vertical_policy']
    require(isinstance(receipt, dict) and set(receipt) == {
        'source', 'digest', 'version', 'vertical', 'collision'}, 'VERTICAL_POLICY_SCHEMA')
    require(isinstance(receipt['source'], str) and receipt['source'].strip()
            and (not source or receipt['source'] == source), 'VERTICAL_POLICY_SOURCE')
    document = {key: receipt[key] for key in ('version', 'vertical', 'collision')}
    version = document['version']
    require(type(version) is int and version in (1, 2) and (version == 2 or not needs_v2),
            'VERTICAL_POLICY_VERSION_UNSUPPORTED')
    if version == 1:
        policy, fields, digest = _vertical_v1(document)
    else:
        policy = parse_policy(document)
        require(document == policy.as_dict(), 'VERTICAL_POLICY_SCHEMA')
        fields, digest = policy_fields(policy), policy.digest
    require(receipt['digest'] == digest, 'VERTICAL_INPUT_MISMATCH')
    return policy, fields


def verify_vertical_binding(launch, data, result, issued, events):
    """Bind launch receipt, kernel choice, issued box poses and execution record."""
    from luggage_decision_tools.live import selected_vertical
    selected = result.get('selected')
    require(isinstance(selected, dict), 'INVALID_VERTICAL_SELECTION')
    placement = selected.get('placement', {})
    require(isinstance(placement, dict), 'INVALID_VERTICAL_SELECTION')
    policy, fields = _vertical_receipt(launch, placement)
    applied = events('vertical_selection')
    if policy is None:
        require(not {'vertical_policy', 'policy_digest', 'tool_arm_planning_margin_m'} & data.keys()
                and 'policy_digest' not in result and 'chosen_vertical' not in selected
                and 'world_from_settled_tool' not in selected and 'admissible_gaps_m' not in placement
                and not applied, 'UNEXPECTED_VERTICAL_CHOICE')
        return None
    recorded = {k: data.get(k) for k in fields}
    require(json.dumps(recorded, sort_keys=True) == json.dumps(fields, sort_keys=True),
            'VERTICAL_INPUT_MISMATCH')
    gaps = placement.get('admissible_gaps_m')
    require(isinstance(gaps, list) and all(type(g) in (float, int) and
            g in policy.vertical.release_gap_candidates_m for g in gaps)
            and len(gaps) == len(set(gaps)), 'CPP_RELEASE_GAP_MISMATCH')
    try:
        choice = selected_vertical(policy, result)
    except (KeyError, TypeError) as error:
        raise ValueError('INVALID_VERTICAL_SELECTION') from error
    require(json.dumps(applied, sort_keys=True) == json.dumps([asdict(choice)], sort_keys=True),
            'VERTICAL_EXECUTION_MISMATCH')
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


def prior_box_commit(execution, plan, final, transition, release, *, saturation=False):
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
    cargo = PlacedGeometry.from_record(transition['authority'])
    if saturation and cargo.geometry.phase == 'settled':
        observed = _settled_top_source(execution, manifest['records'], final, transition, release, cargo)
        return cargo, observed
    published = OperationMapSource(**release['baseline_source'])
    require(transition['map_revision'] <= published.map_revision
            and OperationMapSource(**release['observed_source']) == final, 'CARGO_RELEASE_SOURCE')
    return cargo, published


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
    if report.get('until_saturation') is True:
        from chain_controller import ControllerReplay
        suffix = ControllerReplay(launch['resolved']).verify(execution, plan, read(execution, 'manifest.json')['records'])
    else:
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
                                             events('released_geometry_evidence')[-1],
                                             saturation=report.get('until_saturation') is True)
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
    if report.get('until_saturation') is True:
        measured = final
        if cargo.geometry.phase == 'settled':
            if cycle['index'] == len(report['cycles']):
                committed, observed = prior_box_commit(execution, plan, final, transition,
                    events('released_geometry_evidence')[-1], saturation=True)
                require(committed == cargo and observed == published, 'TOP_SETTLED_TRANSACTION')
            measured = published
        top = _saturation_coverage(_coverage_records(execution), launch['resolved'], measured)
        require(same_pose(container, suffix.container), 'TOP_CONTAINER')
        _replay_top(execution, launch, pair['goal'], suffix, container, cargo, measured, top)
    else:
        coverage = events('explore_coverage') or events('observed_release')
        top = coverage[-1]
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


def _settled_top_source(execution, records, final, transition, release, cargo):
    from chain_records import read_payload
    from luggage_mapping.observer import identity_record
    from luggage_mapping.receipt_window import IDENTITY_FIELDS
    from uld_occ_observer.srv import ApplyCargoStateV2, ReadCargoGeometry

    observed = OperationMapSource(**release['observed_source'])
    baseline = OperationMapSource(**release['baseline_source'])
    require_source_progress(baseline, observed)
    require_source_progress(observed, final)
    end = max(i for i, r in enumerate(records) if r['file'].endswith('_observed_release.json.gz'))
    before = {r['file'].partition('_')[2]: r for r in records[:end]}
    readback = 'read_cargo_geometry_response.gz'
    require(readback in before and 'cargo_geometry_transition.json.gz' in before, 'TOP_RETAINED')
    previous = json.loads(read_payload(execution, before['cargo_geometry_transition.json.gz']))
    page = deserialize_message(read_payload(execution, before[readback]), ReadCargoGeometry.Response)
    require([json.loads(item) for item in page.geometry_json].count(previous['authority']) == 1,
            'TOP_RETAINED_READBACK')
    names = ('settled_geometry_proof.json.gz', 'apply_cargo_geometry_request.gz',
             'apply_cargo_geometry_response.gz', 'cargo_geometry_transition.json.gz',
             'settled_geometry_qualification.json.gz', 'released_geometry_evidence.json.gz')
    sequence = [(r['file'].partition('_')[2], r) for r in records[end+1:]]
    ordered = [name for name, _ in sequence if name in names or name == readback]
    require(tuple(ordered[:len(names)]) == names and ordered[len(names):]
            and all(name == readback for name in ordered[len(names):]), 'TOP_SETTLED_ORDER')
    proof, request, response, update, qualification, evidence = (
        read_payload(execution, r) for name, r in sequence if name in names)
    query = deserialize_message(request, ApplyCargoStateV2.Request)
    reply = deserialize_message(response, ApplyCargoStateV2.Response)
    proof_id = sha256(proof)
    old = PlacedGeometry.from_record(previous['authority'])
    require(query.shrink_proof_json.encode() == proof and proof_id == cargo.geometry.qualification_id
            and release['static_geometry_admitted_under_policy'] is True
            and release['temporal_evidence']['qualified'] is True
            and _coverage_fields(json.loads(proof), schema='settled-negative-space-proof-v1',
                                 previous=previous['authority'], source=asdict(observed),
                                 temporal_window_sha256=release['temporal_evidence']['window_sha256'])
            and _coverage_fields(json.loads(qualification), qualified=True,
                                 authority=transition['authority'], qualification_id=proof_id),
            'TOP_SETTLED_PROOF')
    operation = transition['event_id'].split(':')[0]
    require(old.geometry.phase == 'placed_retained' and transition['phase'] == 'settled'
            and previous['map_revision'] <= baseline.map_revision
            and previous['event_id'] == operation + ':placed_retained'
            and query.expected_previous_state_digest == previous['state_digest'] == old.state_digest()
            and cargo.geometry.previous_digest == old.geometry.digest()
            and query.expected_epoch == int(observed.epoch) and query.config_digest == observed.config_digest
            and query.geometry_hash == observed.geometry_hash and query.expected_map_revision == observed.map_revision
            and query.event_id == transition['event_id'] and json.loads(query.update_json) == cargo.update_record(operation)
            and json.loads(update) == transition and json.loads(evidence) == release, 'TOP_SETTLED_REQUEST')
    owner = identity_record(reply.identity)
    require(reply.status == 'OK' and owner['map_revision'] == transition['map_revision']
            == observed.map_revision + 1 <= final.map_revision
            and all(getattr(observed, key) <= owner[key] <= getattr(final, key)
                    for key in ('observed_revision', 'last_integrated_stamp_ns'))
            and all(str(owner[key]) == str(getattr(observed, key)) for key in IDENTITY_FIELDS),
            'TOP_SETTLED_REPLY')
    return observed


def _coverage_records(execution):
    from chain_records import read_payload
    from luggage_mapping.observer import identity_record
    from uld_occ_observer.srv import ReadCargoGeometry

    names = {'settle_sample', 'observed_release', 'explore_acquisitions', 'explore_coverage',
             'explore_motion_outcome', 'explore_view_observation', 'explore_side_completion',
             'released_geometry_evidence'}
    released = False
    readback = None
    for record in json.loads((execution/'manifest.json').read_bytes())['records']:
        name = record['file'].partition('_')[2]
        if name == 'confirm_release_response.gz':
            released = True
        if released and name == 'read_cargo_geometry_response.gz':
            readback = record
        kind = name.removesuffix('.json.gz')
        if kind in names and (released or kind != 'settle_sample'):
            row = json.loads(read_payload(execution, record))
            if kind in ('observed_release', 'explore_acquisitions'):
                captures = row['captures'] if kind == 'explore_acquisitions' else [row]
                require(readback and captures, 'TOP_CAPTURE')
                page = deserialize_message(read_payload(execution, readback), ReadCargoGeometry.Response)
                source = captures[-1]['source']
                require(page.status == 'OK' and page.validity.state == 'VALID'
                        and page.validity.epoch == page.identity.epoch
                        and page.validity.generation == source['validity_generation']
                        and all(str(value) == str(source[k]) for k, value in identity_record(page.identity).items()),
                        'TOP_READBACK')
            if kind != 'settle_sample' or row['stable'] is True:
                yield kind, row


def _release_prediction(execution, records, config, launch, goal, suffix, container, measured, released):
    from chain_scene import execution_snapshot
    from chain_records import read_payload
    from luggage_description.operation_ratios import replay_ratios
    from luggage_packing.continuous_support import CONTINUOUS, support_settings
    from luggage_perception.ros_suction_domain import domain_from_message
    from luggage_planning.joint_operation.placement_admission import domain_support
    from luggage_planning.placement_prior.requests import admit_placement_targets

    end, = [i for i, (name, _) in enumerate(records) if name == 'confirm_release_request']
    names = ('settled_box_admission.json', 'native_suffix_verdict.json', 'strict_motion_outcome.json')
    history = [(i, name, row) for i, (name, row) in enumerate(records[:end]) if name in names]
    require(tuple(name for _, name, _ in history[-3:]) == names, 'TOP_LEG4_ORDER')
    admission, native, motion = [json.loads(read_payload(execution, row)) for _, _, row in history[-3:]]
    source = OperationMapSource(**admission['map_source'])
    samples = [r for name, r in records[history[-1][0]+1:end] if name == 'settle_sample.json']
    require(samples, 'TOP_RELEASE_SETTLE')
    sample = json.loads(read_payload(execution, samples[-1]))
    require(sample['stable'] is True and type(sample['stamp_ns']) is int
            and source.last_integrated_stamp_ns <= sample['stamp_ns'] <= released, 'TOP_RELEASE_STAMP')
    geometry = suffix.measured_geometry
    require_source_progress(source, measured)
    require(native['index'] == motion['index'] == 4 and native['accepted'] is True
            and native['map_revision'] == source.map_revision and motion['success'] is True
            and admission['geometry_digest'] == geometry.digest(), 'TOP_LEG4')
    snapshot = execution_snapshot(execution, records[:history[-3][0]], config, launch,
                                  goal.plan.request_id, source)
    policy = launch['support_policy']
    require(policy['policy'] == CONTINUOUS, 'TOP_SUPPORT_POLICY')
    params = domain_support(domain_from_message(goal.top_domain), support_settings(CONTINUOUS, policy['thresholds']),
                            replay_ratios(launch).min_support_ratio)
    params['max_combined_release_drop_m'] = launch['vertical_policy']['vertical']['max_combined_release_drop_m']
    collision = launch['collision_policy']
    margin = collision['collision_margin_m']
    target = container.inverse().compose(suffix.issued.world_from_settled_box)
    verdicts = []
    accepted, = admit_placement_targets(snapshot.surface, geometry.measured_dimensions_wdh, (target,),
        volume=snapshot.volume, geometry=geometry, release_gap_m=suffix.release_gap_m, support_params=params,
        obstacle_margin_xyz=(margin, margin, collision['vertical_collision_margin_m']), on_verdict=verdicts.append)
    require(accepted and _coverage_fields(admission, verdict=verdicts[0]), 'TOP_LEG4_PREDICTION')
    return verdicts[0]['predicted_settlement_interval_m']


def _replay_top(execution, launch, goal, suffix, container, cargo, measured, top):
    from chain_scene import execution_snapshot
    from chain_records import read_payload
    from luggage_description.payload_geometry.phase_geometry import carried_geometry
    from luggage_mapping.observer import ObserverConfiguration
    from luggage_planning.joint_operation.release_coverage import release_coverage
    from luggage_planning.joint_operation.revalidation import settled_box_from_release

    runtime = execution.parent.parent
    path = single(runtime/'map_owner', '*/geometry.yaml')
    config = ObserverConfiguration.load(path, path.with_name('observer.yaml'))
    require(config.elevation_stats.enabled and asdict(config.elevation_stats) == launch['elevation_stats'],
            'TOP_ELEVATION_POLICY')
    records = [(r['file'].partition('_')[2].removesuffix('.gz'), r)
               for r in json.loads((execution/'manifest.json').read_bytes())['records']]
    end = max(i for i, (name, _) in enumerate(records) if name == 'observed_release.json')
    receipt = json.loads(read_payload(execution, records[end][1]))
    interval = _release_prediction(execution, records, config, launch, goal, suffix, container, measured,
                                   receipt['release_stamp_ns'])
    geometry = suffix.measured_geometry
    require(geometry.digest() == cargo.geometry.measurement_geometry_digest, 'TOP_ATTACHMENT')
    released = settled_box_from_release(suffix.model, suffix.issued, geometry, container, suffix.release_gap_m)
    target = container.inverse().compose(released)
    carried = carried_geometry(geometry, object_id=cargo.geometry.object_id, measurement_id=goal.plan.observation_id)
    retained = carried.retain_after_release('release_pending').retain_after_release('placed_retained')
    authority = PlacedGeometry(retained, 'container_link', target.translation, target.quaternion_xyzw)
    snapshot = execution_snapshot(execution, records[:end], config, launch, goal.plan.request_id, measured)
    require(snapshot.volume.cargo_geometry_json.count(authority.state_json()) == 1
            and cargo.nominal_translation == target.translation and cargo.nominal_quaternion_xyzw == target.quaternion_xyzw
            and (cargo.geometry == retained or (cargo.geometry.phase == 'settled'
                 and cargo.geometry.previous_digest == retained.digest())), 'TOP_RELEASE_GEOMETRY')
    confirmation = snapshot.surface.confirmation()
    actual = release_coverage(snapshot.surface.record(), target, geometry.measured_dimensions_wdh,
        min_observed_ratio=top['min_observed_ratio'], measured_top=confirmation.get('measured_top_z_container'),
        elevation_stats=confirmation['elevation_stats_v1'], release_stamp_ns=receipt['release_stamp_ns'],
        predicted_settlement_interval_m=interval,
        max_predicted_settlement_m=launch['support_policy']['thresholds']['max_predicted_settlement_m'])
    require(actual['accepted'] and _coverage_fields(receipt, sample_columns=actual['expected_columns'],
            matched_columns=actual['matched_columns'], observed_ratio=actual['observed_ratio'],
            predicted_settlement_interval_m=interval, midpoint_top_z_container=actual['midpoint_top_z_container'])
            and ('expected_columns' not in top or _coverage_fields(top, **actual)), 'TOP_MEASURED_COVERAGE')
    qualification, = [json.loads(read_payload(execution, r)) for name, r in records
                      if name == 'settled_geometry_qualification.json']
    estimate = qualification['settled_top_estimate_container']
    require(estimate['snapshot_identity'] == asdict(measured)
            and estimate['evidence_digest'] == snapshot.volume.elevation_evidence_digest, 'TOP_ELEVATION_DIGEST')


def _coverage_fields(row, **expected):
    return (json.dumps({k: row.get(k) for k in expected}, sort_keys=True, allow_nan=False)
            == json.dumps(expected, sort_keys=True, allow_nan=False))


def _coverage_counts(row, minimum, *, observed=False, fresh=True):
    total = row['sample_columns' if observed else 'expected_columns']
    matched = row['matched_columns']
    require(type(total) is type(matched) is int and total > 0 and 0 <= matched <= total
            and type(row['min_observed_ratio']) in (int, float) and row['min_observed_ratio'] == minimum
            and type(row['observed_ratio']) in (int, float) and row['observed_ratio'] == matched / total
            and row['accepted'] is (fresh and matched / total >= minimum), 'TOP_COUNTS')
    return total, row.get('predicted_settlement_interval_m'), row.get('midpoint_top_z_container'), matched


def _coverage_acquisition(row, previous, released, settled):
    from luggage_mapping.receipt_window import IDENTITY_FIELDS

    require(_coverage_fields(row, release_stamp_ns=released, settled_stamp_ns=settled)
            and row['captures'], 'TOP_ACQUISITION')
    reads = 0
    for i, capture in enumerate(row['captures']):
        source = OperationMapSource(**capture['source'])
        require_source_progress(previous, source)
        attempts = capture['lease_attempts']
        require(type(attempts) is int and 1 <= attempts <= 2 and reads + attempts <= 3
                and (source.last_integrated_stamp_ns >= settled) == (i == len(row['captures'])-1),
                'TOP_FRESH_READ')
        hint = capture['receipt']
        if hint is not None:
            require(hint['identity'] == {k: getattr(previous, k) for k in IDENTITY_FIELDS}
                    and all(type(hint[k]) is int for k in ('observed_revision', 'map_revision',
                                                           'last_integrated_stamp_ns', 'input_stamp_ns'))
                    and previous.observed_revision < hint['observed_revision'] <= source.observed_revision
                    and previous.map_revision <= hint['map_revision'] <= source.map_revision
                    and settled <= hint['last_integrated_stamp_ns'] <= source.last_integrated_stamp_ns
                    and 0 < hint['input_stamp_ns'] <= hint['last_integrated_stamp_ns'], 'TOP_INTEGRATION')
        previous = source
        reads += attempts
    return previous, reads-1


def _saturation_coverage(records, profile, final):
    from collections import deque
    from luggage_description.operation_ratios import checked_ratio

    rows = deque(records)
    def take(kind):
        require(rows and rows[0][0] == kind, 'TOP_MISSING_' + kind)
        return rows.popleft()[1]

    minimum = checked_ratio('post_place_min_coverage_ratio', profile['post_place_min_coverage_ratio'])
    limit = int(profile['operation_post_place_views'])
    require(0 <= limit <= 3 and rows and rows[-1][0] == 'released_geometry_evidence', 'TOP_EVIDENCE')
    geometry = rows.pop()[1]
    baseline = OperationMapSource(**geometry['baseline_source'])
    first = take('settle_sample')['stamp_ns']
    require(type(first) is int and _coverage_fields(geometry, settled_stamp_ns=first,
            observed_source=asdict(final)), 'TOP_GEOMETRY')
    initial = take('observed_release')
    released = initial['release_stamp_ns']
    require(type(released) is int and 0 < released < first, 'TOP_RELEASE_TIME')

    def observation(row, terminal):
        source = OperationMapSource(**row['source'])
        stamp = source.last_integrated_stamp_ns
        require(_coverage_fields(row, final=terminal, release_stamp_ns=released,
                                 settled_view_stamp_ns=first, actual_acquisition_stamp_ns=stamp)
                and (not terminal or (source == final and row['accepted'] is True)), 'TOP_RELEASE')
        return source, _coverage_counts(row, minimum, observed=True, fresh=stamp >= first)

    if not limit:
        previous, prior = baseline, None
        while True:
            source, counts = observation(initial, not rows)
            require_source_progress(previous, source)
            require(source.last_integrated_stamp_ns >= first and initial['accepted'] is (not rows)
                    and (prior is None or (counts[:-1] == prior[:-1] and (source != previous or counts == prior))),
                    'TOP_RETRY')
            if not rows:
                return initial
            previous, prior = source, counts
            initial = take('observed_release')

    source, counts = observation(initial, False)
    require(source == baseline, 'TOP_BASELINE')
    settled = first
    for views in range(limit+1):
        acquisition = take('explore_acquisitions')
        source, index = _coverage_acquisition(acquisition, source, released, settled)
        if not views:
            require(acquisition['captures'][0]['source'] == initial['source'], 'TOP_INITIAL_CAPTURE')
        view = take('explore_view_observation') if views else None
        top = take('explore_coverage')
        measured = _coverage_counts(top, minimum)
        require(measured[:-1] == counts[:-1] and (source != baseline or measured == counts), 'TOP_FOOTPRINT')
        if views:
            require(_coverage_fields(view, source=asdict(source), capture_index=index, coverage=top), 'TOP_VIEW')
        if top['accepted']:
            break
        require(views < limit, 'TOP_EXHAUSTED')
        while True:
            while rows and rows[0][0] == 'explore_coverage':
                require(take('explore_coverage') == top, 'TOP_REPEATED_COVERAGE')
            motion = take('explore_motion_outcome')
            require(motion['terminal'] is True and type(motion['success']) is bool
                    and motion['success'] is motion['submitted'], 'TOP_MOTION')
            if motion['submitted'] is True:
                break
        stamp = take('settle_sample')['stamp_ns']
        require(type(stamp) is int and stamp > source.last_integrated_stamp_ns, 'TOP_SETTLED')
        settled = stamp
    completion = take('explore_side_completion')
    require(source == final and _coverage_fields(completion, completion_policy='top_fresh', top_accepted=True,
            exit_reason='TOP_ACCEPTED_FRESH', executed_views=views, release_stamp_ns=released,
            settled_stamp_ns=settled, last_integrated_stamp_ns=final.last_integrated_stamp_ns,
            source=asdict(final), coverage=top), 'TOP_COMPLETION')
    _, confirmed = observation(take('observed_release'), True)
    require(not rows and confirmed == measured, 'TOP_CONFIRMATION')
    return top


def verify_newton_cycles(world, attempts, manifest):
    from luggage_newton.step_trace import iter_steps

    steps = iter_steps(world) if manifest.get('size_source') == 'simulation_truth' else None
    for attempt in attempts:
        verify_newton_cycle(world, attempt, manifest, steps=steps)


def verify_newton_cycle(world, attempt, manifest=None, *, steps=None):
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
        frames = [verify_sample(world, request, domain, arrival, hello, steps=steps)]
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


def _replay_terminal_search(cpp, inputs):
    """Run one installed, CPU-only decide request with the original model and scene."""
    import os
    import subprocess
    from tempfile import TemporaryDirectory
    from ament_index_python.packages import get_package_prefix
    from luggage_planning.joint_operation.preparation_profile import (
        DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE)
    from luggage_planning.motion.trajectory_timing import cartesian_joint_limits

    keys = {'operation', 'request_id', 'model_sha256', 'scene_sha256', 'observation_identity',
            'geometry', 'opening', 'boxes', 'start', 'timing_limits', 'candidate_limit',
            'require_opening_knot', 'vertical_policy', 'policy_digest', 'tool_arm_planning_margin_m'}
    require(inputs['operation'] == 'decide' and set(inputs) == keys | {
        'request_start_steady_s', 'scene_cdr_path', 'draft_path', 'motion_path'}, 'SATURATION_REPLAY_INPUT')
    velocity, acceleration = cartesian_joint_limits(
        DEFAULT_VELOCITY_SCALE, DEFAULT_ACCELERATION_SCALE, use_sim_time=True)
    require(inputs['timing_limits'] == dict(velocity=velocity, acceleration=acceleration),
            'SATURATION_REPLAY_LIMITS')
    query = {key: inputs[key] for key in keys}
    urdf, srdf = cpp.parent/'robot.urdf', cpp.parent/'robot.srdf'
    require(sha256(urdf.read_bytes() + srdf.read_bytes()) == inputs['model_sha256'], 'SATURATION_REPLAY_MODEL')
    query['scene_cdr_path'] = str((cpp/'scene.cdr').resolve(strict=True))
    prefix = Path(get_package_prefix('luggage_decision_core'))
    executable = prefix/'lib/luggage_decision_core/decision_core_cli'
    env = os.environ.copy()
    for name in ('ELFIN_DIRECT_CERTIFICATION', 'ELFIN_MOTION_FD', 'LUGGAGE_DECISION_CHECK_TIMING'):
        env.pop(name, None)
    with TemporaryDirectory(prefix='terminal-search-') as scratch:
        query['draft_path'] = 'draft.cdr'
        try:
            process = subprocess.run([executable, urdf.resolve(), srdf.resolve()], cwd=scratch, env=env,
                                     input=(json.dumps(query, allow_nan=False) + '\n').encode(),
                                     capture_output=True, check=True, timeout=35)
            ready, replay = map(json.loads, process.stdout.splitlines())
        except (OSError, subprocess.SubprocessError, ValueError) as error:
            raise ValueError('SATURATION_REPLAY_UNAVAILABLE') from error
        require(ready['ready'] is True and ready['model_sha256'] == inputs['model_sha256'],
                'SATURATION_REPLAY_MODEL')
        require(replay.get('complete') is False and replay.get('search', {}).get('deadline_phase') == '',
                'SATURATION_REPLAY_INCOMPLETE:' + str(replay.get('reason')))
        if 'failed_timed_route' in replay:
            failure = replay['failed_timed_route']
            name = 'draft.cdr-failed-route.cdr'
            raw = (Path(scratch)/name).read_bytes()
            recorded = (cpp/name).read_bytes()
            require(failure['path'] == name and sha256(raw) == failure['sha256']
                    and deserialize_message(raw, ValidateRouteV2.Request) ==
                        deserialize_message(recorded, ValidateRouteV2.Request), 'SATURATION_FAILED_ROUTE')
            failure.update(path=inputs['draft_path'] + '-failed-route.cdr', sha256=sha256(recorded))
    return replay


def _compare_terminal_search(result, replay, generation):
    """Compare every emitted field in order except for process-local clock readings."""
    import math
    from luggage_planning.joint_operation.preparation_profile import CPP_PREPARE_LIMIT_S

    def same(left, right):
        # Keep JSON booleans distinct from integer counters and reject NaN.
        return json.dumps(left, sort_keys=True, allow_nan=False) == json.dumps(right, sort_keys=True, allow_nan=False)

    def timed(row, clocks):
        checked = row.copy()
        for key in clocks:
            value = row[key]
            require(type(value) in (float, int) and math.isfinite(value) and 0 <= value < CPP_PREPARE_LIMIT_S,
                    'SATURATION_SEARCH_TIMING')
            checked[key] = value > 0
        return checked

    def leg(row):
        return timed(row, ('synthesis_s', 'sample_validation_s'))

    def attempt(row):
        return dict(row, stage_timings=[leg(stage) for stage in row['stage_timings']])

    def summary(row, expected_generation):
        require(type(row['scene_generation']) is int and row['scene_generation'] == expected_generation,
                'SATURATION_SCENE_GENERATION')
        require(row['timing']['ik_prescreen_s'] == row['ik_prescreen_s']
                and row['timing']['synthesis_s'] == row['synthesis_s'], 'SATURATION_SEARCH_TIMING')
        data = timed(row, ('elapsed_s', 'ik_prescreen_s', 'synthesis_s', 'sample_validation_s'))
        data.pop('scene_generation')
        data.pop('attempts')
        data['timing'] = timed(row['timing'], row['timing'])
        data['last_route_diagnostics'] = [leg(item) for item in row['last_route_diagnostics']]
        search = row['search']
        data['search'] = dict(search, wall_s=timed(search['wall_s'], search['wall_s']),
                              endpoints=[timed(endpoint, ('wall_s',)) for endpoint in search['endpoints']])
        return data

    require(same(summary(result, generation), summary(replay, FIRST_SCENE_GENERATION)),
            'SATURATION_SEARCH_TRACE')
    require(len(result['attempts']) == len(replay['attempts']), 'SATURATION_ATTEMPT_COUNT')
    for index, (actual, expected) in enumerate(zip(result['attempts'], replay['attempts'], strict=True)):
        require(same(attempt(actual), attempt(expected)), f'SATURATION_ATTEMPT:{index}')


def _terminal_search(result, response, request, inputs, cpp, generation):
    """A bounded negative result must account for the search, including an empty pool."""
    from luggage_planning.joint_operation.preparation_profile import CPP_PREPARE_LIMIT_S
    from simulation_verdict import SATURATION_REASON

    box, = inputs['boxes']
    geometry = inputs['geometry']
    gap_count = len(inputs['vertical_policy']['release_gap_candidates_m'])
    search = result['search']
    require(result['status'] == 'DIAGNOSTIC_RESULT_REQUIRES_CERTIFICATION'
            and result['complete'] is result['execution_authority'] is False
            and 'RuntimeError:PREPARE:CPP_DECISION_REFUSED:' + result['reason'] == SATURATION_REASON
            and result['scheduler_version'] == 'contact-scene-prefix-v2'
            and not {'selected', 'draft_sha256', 'draft_motion_sha256', 'certificate',
                     'timeout', 'timed_out', 'deadline_phase'} & result.keys()
            and set(search) == {'bindings', 'deadline_phase', 'endpoint_memo', 'endpoints', 'guides',
                                'pickup_prefix', 'placements', 'route_prefix', 'wall_s'}
            and search['deadline_phase'] == ''
            and 0 < result['elapsed_s'] <= response.elapsed_s < min(request.budget_s, CPP_PREPARE_LIMIT_S)
            and result['search_accounted_bytes'] == 0, 'SATURATION_SEARCH')

    def count(n):
        return type(n) is int and n >= 0

    def healthy(reason):
        return isinstance(reason, str) and not re.search(
            'DEADLINE|TIME.?OUT|TIMED.?OUT|CANCEL|INTERRUPT', reason, re.I)

    placements = search['placements']
    for name in ('generated', 'admitted', 'visited', 'selected'):
        pool = placements[name]
        poses, unique = pool['directed_poses'], pool['unique_xy']
        layers = pool['by_layer_yaw']
        require(count(poses) and count(unique) and unique <= poses and bool(poses) == bool(unique)
                and isinstance(layers, list) and all(count(r['unique_xy']) and 0 < r['unique_xy'] <= unique
                                                       for r in layers)
                and sum(r['unique_xy'] for r in layers) == poses, 'SATURATION_PLACEMENTS')
    require(placements['selected']['directed_poses'] == 0
            and placements['visited'] == placements['admitted']
            and placements['visited']['directed_poses'] <= placements['generated']['directed_poses']
            and count(placements['lookahead_expanded']), 'SATURATION_PLACEMENTS')
    bindings = search['bindings']
    require(isinstance(bindings, list) and bool(bindings) == bool(placements['visited']['directed_poses'])
            and len({(b['contact_rank'], b['gap_slot']) for b in bindings}) == len(bindings)
            and all(count(b['contact_rank']) and b['contact_rank'] < len(box['contacts'])
                    and count(b['gap_slot']) and b['gap_slot'] < gap_count
                    and count(b['available']) and count(b['visited'])
                    and 0 < b['available'] == b['visited'] <= placements['visited']['directed_poses']
                    for b in bindings), 'SATURATION_BINDINGS')
    guides, attempts = search['guides'], result['attempts']
    require(isinstance(attempts, list) and all(count(guides[k]) for k in
            ('proposed', 'filtered', 'prescreened', 'routed'))
            and guides['proposed'] == guides['filtered'] + guides['prescreened']
            and guides['routed'] <= guides['prescreened'] <= len(attempts) <= guides['proposed']
            and bool(bindings) == bool(guides['proposed'])
            and isinstance(search['endpoints'], list) and bool(search['endpoints']) == bool(guides['prescreened'])
            and guides['prescreened'] == sum(bool(a['endpoint_probes']) for a in attempts)
            and all(healthy(reason) for e in search['endpoints'] for reason in e['terminal_failures'])
            and [row['leg_index'] for row in result['last_route_diagnostics']] == list(range(6))
            and all(healthy(row['reason']) for row in result['last_route_diagnostics']),
            'SATURATION_GUIDES')
    for attempt in attempts:
        placement = attempt['placement']
        require(attempt['reason'] and healthy(attempt['reason'])
                and count(attempt['completed_legs']) and attempt['completed_legs'] < 6
                and all(healthy(probe['reason']) for probe in attempt['endpoint_probes'])
                and placement['box_id'] == box['id']
                and placement['support_policy'] == geometry['support_policy']
                and placement['elevation_evidence_digest'] == geometry['elevation_evidence_digest']
                and set(placement['support_authority'].removesuffix(';').split(';')) == {geometry['identity']},
                'SATURATION_ATTEMPT')
    _compare_terminal_search(result, _replay_terminal_search(cpp, inputs), generation)


def _attachment_limits(world, profile):
    """Resolve the same attachment policy as resolved_configuration and Prepare."""
    from luggage_description.payload_geometry.payload_envelope import LocalAxisMarginPolicy
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy

    key = 'attachment_geometry_config'
    configured, origin = profile.get(key), profile.sources.get(key)
    require(isinstance(configured, str) and isinstance(origin, str) and origin
            and (origin == 'CLI') == bool(configured), 'SATURATION_ATTACHMENT_CONFIG')
    if not configured:
        return load_attachment_geometry_policy()

    run = profile.get('operation_run_dir')
    require(isinstance(run, str) and Path(run).is_absolute() and Path(run).name == 'operation'
            and '..' not in Path(run).parts and profile.sources.get('operation_run_dir') == 'CLI'
            and re.fullmatch(r'attachment-[0-9a-f]{64}\.yaml', Path(configured).name)
            and configured == str(Path(run).parent/Path(configured).name), 'SATURATION_ATTACHMENT_PATH')
    snapshot = world/Path(configured).name
    require(not snapshot.is_symlink() and snapshot.is_file(), 'SATURATION_ATTACHMENT_SNAPSHOT')
    limits = load_attachment_geometry_policy(snapshot)
    require(isinstance(limits, LocalAxisMarginPolicy)
            and min(limits.longitudinal_margin_m, limits.lateral_margin_m) >= .01
            and profile.get('eval_declared_size') == 'false', 'SATURATION_ATTACHMENT_POLICY')
    return limits


def _terminal_contacts(request, domain, box, read_capture, batches, model, limits):
    """Rebuild the measured contacts in the order presented to bounded search."""
    from luggage_description.payload_geometry.payload_envelope import departure_fields
    from luggage_msgs.srv import EvaluateFrozenSuctionV2, RetainSuctionObservationV2
    from luggage_perception.frozen_suction_service import binding_from_message
    from luggage_planning.joint_operation.contacts import contact_query, contact_evidence
    from luggage_planning.joint_operation.contact_binding import derive_contact_geometry

    retained = read_capture('observation_retain_response', RetainSuctionObservationV2.Response)
    binding = binding_from_message(retained.binding)
    require(retained.retained and binding.request_id == request.request_id
            and binding.domain_sha256 == binding.observation_id == request.observation_id
            and binding.box_id == domain.box_id and binding.generation == domain.generation
            and binding.contact_model_hash == domain.contact_model_hash == model.identity_hash
            and binding.stamp_ns == domain.stamp_ns,
            'SATURATION_RETAINED_DOMAIN')
    accepted = {}
    for _ in range(batches):
        sent = read_capture('quality_frozen_request', EvaluateFrozenSuctionV2.Request)
        reply = read_capture('quality_frozen_response', EvaluateFrozenSuctionV2.Response)
        require(sent.binding == retained.binding and sent.detection == request.detection
                and reply.samples_sha256 == binding.samples_sha256, 'SATURATION_CONTACT')
        query = contact_query(domain, sent.detection, sent.queries, model, budget_s=sent.budget_s,
                              max_refinements=sent.max_refinements, expected_policy_sha256=binding.quality_policy_sha256)
        evidence = contact_evidence(reply, query, domain, model)
        require(evidence.complete, 'SATURATION_CONTACT:' + evidence.reason)
        for contact in evidence.contacts:
            key = contact.quality.evidence_sha256
            accepted[key] = contact
    rows, fitted = [], {}
    for key, contact in accepted.items():
        fit = derive_contact_geometry(domain, contact, limits, request.observation_id, 0, None)
        fitted[key] = fit
        offset, envelope = fit.grasp.box_from_tcp, fit.geometry.conservative
        collision = Transform(envelope.t_tcp_box_translation, envelope.t_tcp_box_quaternion_xyzw)
        rows.append(dict(observation_id=key, offset_box_m=offset.translation, box_from_tool=asdict(offset),
                         collision_dimensions_wdh=envelope.dimensions_wdh,
                         tool_from_collision_box=asdict(collision), **departure_fields(envelope)))
    require(rows and json.dumps(box['contacts'], sort_keys=True, allow_nan=False)
            == json.dumps(rows, sort_keys=True, allow_nan=False),
            'SATURATION_CONTACTS')
    return fitted


def _prefix_attachment(prepare, request, response, domain_msg, read_capture, batches, model, limits):
    """Bind each loaded plan to a contact derived under the same policy as the refusal."""
    from luggage_description.payload_geometry.transport import geometry_to_message
    from luggage_msgs.msg import SuctionTopDomainV2
    from luggage_perception.ros_suction_domain import domain_from_message

    cpp = prepare/'cpp'/sha256(request.request_id.encode())
    inputs = json.loads((cpp/'input.json').read_bytes())
    box, = inputs['boxes']
    plan = response.plan
    domain = domain_from_message(domain_msg)
    require(read_capture('prepare_request', PrepareJointOperationV2.Request) == request
            and read_capture('domain_admission_input', SuctionTopDomainV2) == domain_msg
            and response.success and plan.request_id == request.request_id == inputs['request_id']
            and plan.observation_id == request.observation_id == domain_msg.domain_sha256 == inputs['observation_identity']
            and plan.box_id == domain.box_id and box['id'] == domain.instance_id
            and plan.generation == domain.generation == request.generation
            and plan.contact_model_hash == domain.contact_model_hash
            and box['dimensions_wdh'] == list(domain.box_wdh), 'SATURATION_PREFIX_CONTACT')
    contacts = _terminal_contacts(request, domain, box, read_capture, batches, model, limits)
    selected = json.loads((cpp/'result.json').read_bytes())['selected']
    fit = contacts.get(selected['contact_sha256'])
    require(fit is not None and same_pose(fit.grasp.box_from_tcp, Transform(**selected['box_from_tool']))
            and plan.predicted_attachment == geometry_to_message(fit.geometry), 'SATURATION_PREFIX_ATTACHMENT')


def _lease_number(lease):
    token = re.fullmatch(r'([0-9]+):([1-9][0-9]{0,19})', lease.handle)
    require(token and token[1] == str(lease.identity.epoch) and int(token[2]) < 2**64, 'SATURATION_LEASE_TOKEN')
    return int(token[2])


def _diagnostic_receipt(config, lease, take):
    from luggage_mapping.observer import ObserverSnapshotPort, identity_record, validate_surface_columns
    from luggage_mapping.surface import elevation_columns
    from uld_occ_observer.srv import ReadCells, ReadElevationStatsV1, ReadSurface

    identity = identity_record(lease.identity)
    generation = lease.validity.generation

    def pages(name, service, count, evidence=None):
        def fetch(**args):
            require(take('observer_' + name + '_request', service.Request) == service.Request(**args),
                    'SATURATION_DIAGNOSTIC_PAGE')
            return take('observer_' + name + '_response', service.Response)
        return ObserverSnapshotPort.read_pages(config, name, lease.handle, count, identity,
                                               generation, fetch, evidence=evidence)

    nx, ny, nz = config.dimensions_xyz
    columns = pages('read_surface', ReadSurface, nx*ny)
    evidence = bytearray()
    states = pages('read_cells', ReadCells, nx*ny*nz, evidence)
    validate_surface_columns(config, columns, states, evidence)
    receipt = dict(purpose='diagnostic_only', identity=identity, validity_generation=generation,
                   stale=lease.stale, age_ns=lease.age_ns, surface_columns=len(columns), volume_cells=len(states))
    if config.elevation_stats.enabled:
        layer = pages('read_elevation_stats_v1', ReadElevationStatsV1, nx*ny)
        bounds = config.descriptor()
        data = elevation_columns(layer, nx*ny, bounds['floor_z'], bounds['ceiling_z'])
        require(sha256(data) == layer['evidence_digest'], 'SATURATION_DIAGNOSTIC_ELEVATION')
        receipt['elevation_evidence_digest'] = layer['evidence_digest']
    return receipt


def _terminal_driver_leases(driver, report, config, lease, server_ns):
    from collections import deque
    from chain_records import decode_cdr, read_payload
    from luggage_mapping.observer import (DEFAULT_OBSERVER_MAX_AGE_MS, CaptureRetry, LeaseIdentity, admit_response,
                                          capture_validity_error, declaration_only, identity_record, lease_age_admitted,
                                          matches_configuration, release_acknowledged)
    from uld_occ_observer.msg import UpdateReceipt
    from uld_occ_observer.srv import GetSnapshot, GetValidity, ReleaseSnapshot

    def message(row, schema):
        require(row['ros_type'] == schema.__module__ + '.' + schema.__name__, 'SATURATION_DRIVER_LEASE_TYPE')
        return decode_cdr(read_payload(driver, row), schema, 'SATURATION_DRIVER_LEASE_CDR')

    records = report['records']
    start = max(i for i, r in enumerate(records) if re.fullmatch(r'\d+_top_domain\.cdr', r['file']))
    pending = False
    previous = 0
    events = deque()
    for number, row in enumerate(records[start+1:], start+1):
        kind = row['file'].partition('_')[2].removesuffix('.cdr')
        if not kind.startswith(('observer_', 'read_cargo_geometry', 'prepare_', 'failure_validity_', 'failure_map_')):
            continue
        if kind == 'failure_map_receipt' and row['ros_type'] == UpdateReceipt.__module__ + '.' + UpdateReceipt.__name__:
            continue
        stamp = row.get('wall_monotonic')
        require(row['file'] == f'{number:04d}_{kind}.cdr' and type(stamp) in (int, float)
                and previous < stamp < float('inf'), 'SATURATION_DRIVER_LEASE_ORDER')
        previous = stamp
        if kind == 'observer_release_response':
            require(pending and release_acknowledged(message(row, ReleaseSnapshot.Response)),
                    'SATURATION_DRIVER_LEASE_RELEASE')
            pending = False
            continue
        if kind in ('observer_get_snapshot_request', 'observer_release_request'):
            require(not pending, 'SATURATION_DRIVER_LEASE_ORDER')
            pending = kind == 'observer_release_request'
        events.append((kind, row))
    require(not pending, 'SATURATION_DRIVER_LEASE_RELEASE')

    def take(kind, schema=None):
        require(events and events[0][0] == kind, 'SATURATION_DRIVER_LEASE_ORDER:' + kind)
        row = events.popleft()[1]
        return message(row, schema) if schema else row

    def acquire(stage, diagnostic=False):
        take(stage + '_validity_request', GetValidity.Request)
        validity = take(stage + '_validity_response', GetValidity.Response)
        epoch = lease.identity.epoch
        require(not capture_validity_error(validity, config, epoch, lease.validity.generation),
                'SATURATION_DRIVER_LEASE_VALIDITY')
        query = take('observer_get_snapshot_request', GetSnapshot.Request)
        result = take('observer_get_snapshot_response', GetSnapshot.Response)
        identity = identity_record(result.identity)
        admit_response(result, identity, lease.validity.generation)
        stale = result.age_ns > DEFAULT_OBSERVER_MAX_AGE_MS*10**6 and not declaration_only(identity)
        require(query == GetSnapshot.Request(expected_epoch=epoch, max_age_ms=DEFAULT_OBSERVER_MAX_AGE_MS,
                                             allow_stale=diagnostic)
                and result.identity.epoch == epoch and result.stale is stale and matches_configuration(result.identity, config)
                and lease_age_admitted(result, DEFAULT_OBSERVER_MAX_AGE_MS, static_environment=diagnostic),
                'SATURATION_DRIVER_LEASE')
        return result

    pin = acquire('prepare')
    take('prepare_joints')
    begin = take('prepare_request')['wall_monotonic']
    end = take('prepare_response')['wall_monotonic']
    require(begin <= server_ns[0]/1e9 < server_ns[1]/1e9 <= end, 'SATURATION_DRIVER_LEASE_ORDER')
    require(take('observer_release_request', ReleaseSnapshot.Request).handle == pin.handle,
            'SATURATION_DRIVER_LEASE_RELEASE')
    require(pin.identity.map_revision == lease.identity.map_revision
            and _lease_number(pin) < _lease_number(lease), 'SATURATION_LEASE_TOKEN')
    CaptureRetry(LeaseIdentity.from_response(pin)).check_replacement(lease)
    if events or report.get('capture_complete') is True:
        diagnostic = acquire('failure', diagnostic=True)
        require(_lease_number(lease) < _lease_number(diagnostic), 'SATURATION_LEASE_TOKEN')
        CaptureRetry(LeaseIdentity.from_response(lease)).check_replacement(diagnostic)
        expected = _diagnostic_receipt(config, diagnostic, take)
        require(take('observer_release_request', ReleaseSnapshot.Request).handle == diagnostic.handle,
                'SATURATION_DRIVER_LEASE_RELEASE')
        receipt = take('failure_map_receipt')
        require(receipt['ros_type'] == 'raw_bytes' and not events
                and json.dumps(json.loads(read_payload(driver, receipt)), sort_keys=True, allow_nan=False)
                == json.dumps(expected, sort_keys=True, allow_nan=False), 'SATURATION_DIAGNOSTIC_RECEIPT')


def _terminal_snapshot(runtime, request, rows, launch, report):
    """Reassemble the terminal observer lease from the recorded request/response pages."""
    from chain_records import decode_cdr, read_payload
    from chain_scene import observer_pages
    from luggage_mapping.observer import (DEFAULT_OBSERVER_MAX_AGE_MS, ObserverConfiguration,
                                          admit_response, identity_record, matches_configuration, release_acknowledged)
    from uld_occ_observer.srv import GetSnapshot, ReleaseSnapshot

    def read_capture(kind, schema):
        require(rows and rows[0]['boundary'] == kind, 'SATURATION_LEASE_ORDER:' + kind)
        return decode_cdr(read_payload(runtime/'prepare', rows.popleft()), schema, 'SATURATION_LEASE_CDR:' + kind)

    path = single(runtime/'map_owner', '*/geometry.yaml')
    config = ObserverConfiguration.load(path, path.with_name('observer.yaml'))
    require(rows and rows[0]['boundary'] == 'prepare_request', 'SATURATION_LEASE_ORDER')
    begin = rows.popleft()['monotonic_ns']
    require(rows and rows.popleft()['boundary'] == 'observation_retain_response', 'SATURATION_LEASE_ORDER')
    lease_request = read_capture('observer_get_snapshot_request', GetSnapshot.Request)
    lease = read_capture('observer_get_snapshot_response', GetSnapshot.Response)
    identity = identity_record(lease.identity)
    generation = lease.validity.generation
    admit_response(lease, identity, generation)
    cap_ns = DEFAULT_OBSERVER_MAX_AGE_MS * 10**6
    require(lease_request.max_age_ms == DEFAULT_OBSERVER_MAX_AGE_MS
            and not lease.stale and 0 <= lease.age_ns <= cap_ns
            and request.robot_state_stamp_ns - identity['last_integrated_stamp_ns'] <= cap_ns,
            'SATURATION_OBSERVER_AGE')
    require(lease.handle and lease_request.exact_revision and matches_configuration(lease.identity, config)
            and lease_request.allow_stale is launch['observer_inputs']['static_environment']
            and str(identity['epoch']) == str(lease_request.expected_epoch) == request.expected_map_epoch
            and identity['map_revision'] == lease_request.expected_revision == request.expected_map_revision
            and identity['geometry_hash'] == request.geometry_hash, 'SATURATION_OBSERVER')
    measured = observer_pages(config, lease, read_capture, launch['scene_revision'], request.request_id)
    release = read_capture('observer_release_request', ReleaseSnapshot.Request)
    reply = read_capture('observer_release_response', ReleaseSnapshot.Response)
    require(release.handle == lease.handle and release_acknowledged(reply), 'SATURATION_LEASE_RELEASE')
    require([row['boundary'] for row in rows] == ['scene_request', 'scene_response', 'prepare_response'],
            'SATURATION_LEASE_ORDER')
    _terminal_driver_leases(runtime/'driver', report, config, lease, (begin, rows[-1]['monotonic_ns']))
    return measured


def _terminal_world(launch, request, ids, inputs, scene, measured, baseline):
    """Bind the complete geometry consumed by the kernel to the independent observer and scene."""
    from dataclasses import replace
    from luggage_description.operation_ratios import replay_ratios
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
    from luggage_decision_tools.live import measured_world
    from luggage_planning.placement_prior.snapshot import build_private_snapshot
    from moveit_msgs.msg import PlanningScene
    from scipy.spatial.transform import Rotation

    config = load_scene_tf_config()
    xyz, rpy = world_transform(config, 'container_link')
    transform = Transform(xyz, Rotation.from_euler('xyz', rpy).as_quat())
    snapshot = build_private_snapshot(measured.surface, baseline, launch['model_sha256'], transform,
                                      volume=measured.volume, **launch['collision_policy'])
    require(sha256(repr(snapshot.identity).encode()) == ids['operation']['snapshot_id']
            and deserialize_message(scene, PlanningScene) == deserialize_message(snapshot.scene_cdr, PlanningScene),
            'SATURATION_SCENE')
    ratios = replay_ratios(launch)
    support = launch['support_policy']
    # CDR padding is not deterministic. After comparing the decoded scene, preserve
    # the exact archived bytes used to compute the cargo scene digest.
    snapshot = replace(snapshot, scene_cdr=scene)
    geometry, opening = measured_world(config, request, snapshot, measured, min_support_ratio=ratios.min_support_ratio,
                                       support_policy=support['policy'], support_thresholds=support['thresholds'],
                                       bearing_policy='prepare')
    require(ids['operation_ratios_sha256'] == ratios.digest and ids['bearing_policy'] == 'prepare'
            and ids['support']['min_support_ratio'] == ratios.min_support_ratio
            and ids['support']['max_combined_release_drop_m'] == inputs['vertical_policy']['max_combined_release_drop_m']
            and all(ids['support'][k] == geometry[k] for k in
                    ('support_policy', 'support_thresholds', 'elevation_evidence_digest'))
            and json.dumps([geometry, opening], sort_keys=True, allow_nan=False)
            == json.dumps([inputs['geometry'], inputs['opening']], sort_keys=True, allow_nan=False),
            'SATURATION_GEOMETRY')


def _terminal_joints(records, message, sent, request, report):
    from luggage_sim_runtime.operation_pickup import JOINTS
    from sensor_msgs.msg import JointState

    samples = [name for name in records if name.endswith('_prepare_joints.cdr')]
    require(len(samples) == len(report['cycles'])
            and records[samples[-1]]['wall_monotonic'] <= records[sent]['wall_monotonic'],
            'SATURATION_PREPARE_JOINTS')
    joints = message(samples[-1], JointState)
    stamp = joints.header.stamp.sec * 10**9 + joints.header.stamp.nanosec
    positions = dict(zip(joints.name, joints.position))
    require(len(joints.name) == len(joints.position) == len(joints.velocity) == len(JOINTS)
            and positions.keys() == set(JOINTS) and not any(joints.velocity)
            and [positions[name] for name in JOINTS] == list(request.start_joints)
            and 0 < stamp == request.robot_state_stamp_ns <= report['failure_post_capture']['start_ns'],
            'SATURATION_PREPARE_JOINTS')


def _terminal_truth(world, request, domain, arrival, hello):
    """Bind the two independently stamped inputs in one pass over the physics trace."""
    from luggage_newton.step_trace import iter_steps
    from luggage_newton.truth_pickup import verify_sample

    stamp = request.robot_state_stamp_ns
    states = iter_steps(world)
    feedback = None

    def pickup_steps():
        nonlocal feedback
        for row in states:
            if row['sim_ns'] == stamp:
                feedback = row
            yield row

    truth = verify_sample(world, request, domain, arrival, hello, steps=pickup_steps())
    if stamp > truth['sim_ns']:
        feedback = next((row for row in states if row['sim_ns'] >= stamp), None)
    require(feedback is not None and feedback['sim_ns'] == stamp == feedback['seq'] * hello['dt_ns']
            and feedback['epoch'] == hello['epoch'] and feedback['arrival'] == arrival
            and feedback['q'] == list(request.start_joints) and feedback['dq'] == [0.] * 6,
            'SATURATION_JOINT_STEP')
    return truth


def verify_terminal_decision(world, report):
    """Verify the next unexecuted arrival before removing it from the loaded prefix.

    Also used before sealing a capture. No verdict or counts from the world manifest
    are needed to reconstruct the refusal.
    """
    from collections import defaultdict, deque
    from functools import partial
    from luggage_decision_tools.input_geometry import domain_bearing_direction
    from luggage_description._share import description_config_path
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_msgs.msg import SuctionTopDomainV2
    from luggage_perception.ros_suction_domain import domain_from_message
    from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID
    from moveit_msgs.srv import GetPlanningScene
    from newton_clock import _payload
    from simulation_receipt import frozen_launch_profile
    from simulation_verdict import SATURATION_REASON

    runtime = world/'operation'
    driver, prepare = runtime/'driver', runtime/'prepare'
    launch = json.loads((runtime/'launch.json').read_bytes())
    manifest = json.loads((world/'manifest.json').read_bytes())
    profile = frozen_launch_profile(world, launch, manifest['operation_config_sha256'])
    require('observer_max_age_ms' not in profile, 'SATURATION_OBSERVER_AGE')
    hello = json.loads((world/'hello.json').read_bytes())
    cycles, completed = report['cycles'], report['completed_boxes']
    previous, last = cycles[-2:]
    require(len(cycles) == last['index'] == len(completed) + 1
            and report['size_source'] == 'simulation_truth' and report['outcome'] == 'INCOMPLETE'
            and last['status'] == 'failed' and not last.get('execute_records')
            and last['reason'] == report['reason'] == SATURATION_REASON, 'SATURATION_TERMINAL')
    records = {row['file']: row for row in report['records']}
    require(len(records) == len(report['records']) and
            [name for name in records if PREPARE_REQUEST_RE.search(name) or PREPARE_RESPONSE_RE.search(name)]
            == [name for cycle in cycles for name in cycle['prepare_records']], 'SATURATION_RECORDS')

    def message(name, schema):
        require(Path(name).name == name, 'SATURATION_RECORDS')
        return load_cdr(driver/name, records[name], schema)

    sent, received = last['prepare_records']
    require(PREPARE_REQUEST_RE.search(sent) and PREPARE_RESPONSE_RE.search(received), 'SATURATION_RECORDS')
    request = message(sent, PrepareJointOperationV2.Request)
    response = message(received, PrepareJointOperationV2.Response)
    _terminal_joints(records, message, sent, request, report)
    rid = request.request_id
    require(rid and rid not in {c['request_id'] for c in cycles[:-1]}
            and not response.success and 'RuntimeError:PREPARE:' + response.reason == SATURATION_REASON
            and response.plan == type(response.plan)(), 'SATURATION_REFUSAL')
    cpp = prepare/'cpp'/sha256(rid.encode())
    ids, inputs, result = [json.loads((cpp/name).read_bytes()) for name in
                           ('identity.json', 'input.json', 'result.json')]
    operation = OperationIdentity(**ids['operation'])
    source = OperationMapSource(**ids['source'])
    geometry = inputs['geometry']
    box, = inputs['boxes']
    scene = (cpp/'scene.cdr').read_bytes()
    require(inputs['operation'] == 'decide' and inputs['request_id'] == operation.request_id == rid
            and inputs['observation_identity'] == operation.observation_id == request.observation_id
            and request.robot_state_stamp_valid and request.robot_state_stamp_ns == operation.robot_state_stamp_ns
            and inputs['start'] == list(request.start_joints)
            and inputs['require_opening_knot'] is True
            and inputs['candidate_limit'] == request.candidate_limit == int(profile['operation_candidate_limit'])
            and inputs['model_sha256'] == operation.model_sha256 == request.expected_model_sha256 == launch['model_sha256']
            and inputs['scene_sha256'] == sha256(scene) and operation.scene_revision == source.scene_revision == launch['scene_revision']
            and result['scene_identity'] == sha256(f'{operation.model_sha256}:{operation.observation_id}:{sha256(scene)}'.encode())
            and not (cpp/'draft.cdr').exists() and not (cpp/'motion.cdr').exists(), 'SATURATION_INPUT')
    require(operation.geometry_hash == request.geometry_hash == source.geometry_hash
            and operation.map_revision == request.expected_map_revision == source.map_revision
            and source.producer == 'observer' and source.epoch == request.expected_map_epoch
            and geometry['identity'] == source.content_sha256
            and sorted(obj['id'] for obj in geometry['placed']) ==
                sorted('joint-operation-placed:' + done['plan_digest'] for done in completed), 'SATURATION_SOURCE')
    policy, fields = _vertical_receipt(launch, {})
    require(policy is not None and launch['vertical_policy']['version'] == 2
            and result['policy_digest'] == policy.digest and all(inputs[k] == v for k, v in fields.items()),
            'SATURATION_POLICY')
    trace = json.loads(response.trace_json)
    require(box['contacts'] and [r for r in trace if r[0] == 'cpp_decision'] ==
            [['cpp_decision', rid, source.content_sha256, len(box['contacts']), result['reason'], None]]
            and [r for r in trace if r[:3] == ['timing', 'root', 'measured_cpp'] and
                 r[4:] == ['completed', rid]] and ['outstanding_rpc_at_response', []] in trace,
            'SATURATION_TRACE')

    preparations = []
    captures = defaultdict(deque)
    lease_rows = deque()
    with (prepare/'boundaries.jsonl').open() as stream:
        for number, row in enumerate(map(json.loads, stream), 1):
            kind = row['boundary']
            if kind == 'prepare_request':
                captures = defaultdict(deque)
                preparations.append(captures)
            observer = kind.startswith(('observer_', 'read_cargo_geometry'))
            if len(preparations) == len(cycles) and (observer or kind in (
                    'prepare_request', 'observation_retain_response', 'scene_request', 'scene_response', 'prepare_response')):
                require(row['file'] == f'{number:05d}.cdr.gz' and type(row.get('monotonic_ns')) is int
                        and row['monotonic_ns'] > (lease_rows[-1]['monotonic_ns'] if lease_rows else 0),
                        'SATURATION_LEASE_ORDER')
                lease_rows.append(row)
            if not observer:
                captures[kind].append(row)
    require(len(preparations) == len(cycles), 'SATURATION_CONTACT_PREPARATIONS')

    def read_capture(kind, schema, *, group=captures):
        require(group[kind], 'SATURATION_MISSING_CAPTURE:' + kind)
        return deserialize_message(_payload(prepare, group[kind].popleft()), schema)

    server = read_capture('prepare_response', PrepareJointOperationV2.Response)
    require(read_capture('prepare_request', PrepareJointOperationV2.Request) == request
            and (server.success, server.reason, server.plan, server.trace_json)
            == (response.success, response.reason, response.plan, response.trace_json),
            'SATURATION_HANDOFF')
    domain_msg = read_capture('domain_admission_input', SuctionTopDomainV2)
    domains = [name for name in records if re.fullmatch(r'\d+_top_domain\.cdr', name)]
    require(len(domains) == len(cycles) and message(domains[-1], SuctionTopDomainV2) == domain_msg,
            'SATURATION_DOMAIN')
    domain = domain_from_message(domain_msg)
    arrival = last['pickup_identity']
    generation = 2*last['index'] - 1
    model = f"carryon_{hello['epoch']}_{generation}"
    require(arrival['model_name'] == operation.box_id == box['id'] == domain.instance_id == domain.box_id == model
            and arrival['expected_generation'] == operation.generation == request.generation == domain.generation == generation
            and domain.stamp_ns == operation.observation_stamp_ns and operation.contact_model_hash == domain.contact_model_hash
            and domain_msg.domain_sha256 == request.observation_id and box['guarded_pickup_departure'] is True
            and box['pickup_object_id'] == BOX_OBJECT_ID
            and box['dimensions_wdh'] == list(domain.box_wdh)
            and Transform(**box['world_from_pick_box']) == Transform(domain.box_xyz_world, domain.box_quaternion_xyzw)
            and box['bearing_direction'] == ids['support']['bearing_direction'] == domain_bearing_direction(
                domain.normal_world, domain.box_quaternion_xyzw, domain.box_wdh, max(domain.shape)*domain.cell_size_m),
            'SATURATION_PICKUP')

    executed = message(previous['execute_records'][-1], ExecuteJointOperationV2.Impl.GetResultService.Response)
    final = map_source_from_message(executed.result.final_map_source)
    require_source_progress(final, source)
    with (world/'vacuum.jsonl').open() as stream:
        switches = [event['switch'] for event in map(json.loads, stream)]
    release = switches[-1]
    require(executed.status == 4 and executed.result.success and completed[-1]['success']
            and previous['plan_digest'] == completed[-1]['plan_digest']
            and final.epoch == completed[-1]['map_epoch']
            and final.map_revision == completed[-1]['map_revision'] < source.map_revision
            and len(switches) == 2*len(completed) and release['operation'] == 'release'
            and release['arrival'] == dict(model_name=previous['pickup_identity']['model_name'],
                                          generation=generation-2)
            and release['epoch'] == hello['epoch'] and release['sim_ns'] == release['seq']*hello['dt_ns']
            and release['sim_ns'] < final.last_integrated_stamp_ns < source.last_integrated_stamp_ns
            and release['sim_ns'] < domain.stamp_ns, 'SATURATION_FRESHNESS')
    limits = _attachment_limits(world, profile)
    contact_model = load_suction_contact_model(description_config_path('suction_contact_model.yaml'))
    for cycle, name, group in zip(cycles[:-1], domains[:-1], preparations[:-1], strict=True):
        sent, received = cycle['prepare_records']
        require(len(group['quality_frozen_request']) == len(group['quality_frozen_response']),
                'SATURATION_PREFIX_CONTACT')
        _prefix_attachment(prepare, message(sent, PrepareJointOperationV2.Request),
                           message(received, PrepareJointOperationV2.Response), message(name, SuctionTopDomainV2),
                           partial(read_capture, group=group), len(group['quality_frozen_request']), contact_model, limits)
    _terminal_contacts(request, domain, box, read_capture, len(captures['quality_frozen_request']), contact_model, limits)
    measured = _terminal_snapshot(runtime, request, lease_rows, launch, report)
    require(asdict(measured.source) == ids['source'], 'SATURATION_OBSERVER')
    baseline = read_capture('scene_response', GetPlanningScene.Response).scene
    require(not any(queue for name, queue in captures.items() if name.startswith(
        ('prepare_', 'domain_admission_input', 'scene_response', 'certification_',
         'quality_frozen_', 'observation_retain_response'))),
        'SATURATION_UNBOUND_CAPTURE')
    _terminal_world(launch, request, ids, inputs, scene, measured, baseline)
    _terminal_search(result, response, request, inputs, cpp, last['index'])
    truth = _terminal_truth(world, request, domain_msg, dict(model_name=model, generation=generation), hello)
    require(truth['epoch'] == hello['epoch'] and truth['sim_ns'] == domain.stamp_ns == truth['seq']*hello['dt_ns']
            and truth['size'] == box['dimensions_wdh'], 'SATURATION_TRUTH')


def completed_prefix(report):
    from simulation_verdict import SATURATION_REASON

    cycles = report['cycles']
    last = cycles[-1]
    require(report.get('until_saturation') is True and report['outcome'] == 'INCOMPLETE'
            and last['status'] == 'failed' and report['reason'] == last['reason'] == SATURATION_REASON
            and not last.get('execute_records') and len(cycles) == len(report['completed_boxes']) + 1 > 1,
            'SATURATION_PREFIX')
    request, response = last['prepare_records']
    require(PREPARE_REQUEST_RE.search(request) and PREPARE_RESPONSE_RE.search(response)
            and last['index'] == len(cycles), 'SATURATION_PREPARE')
    return dict(report, cycles=cycles[:-1],
                records=[r for r in report['records'] if r['file'] not in (request, response)])


def audit(root, *, newton_eval_assets=None):
    def read(folder, name):
        return json.loads((folder/name).read_bytes())

    manifest = read(root, 'manifest.json')
    from simulation_verdict import STEP_ENGINES
    stepped = manifest.get('engine') in STEP_ENGINES
    saturated = manifest.get('until_saturation') is True
    if saturated:
        require(manifest['engine'] == 'mujoco' and manifest['outcome'] == 'SATURATION_CAPTURED'
                and manifest['size_source'] == 'simulation_truth' and manifest.get('run_id'),
                'SATURATION_RUN')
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
            require(manifest['driver']['exit_code'] == int(saturated)
                    and manifest['driver']['wait_stop_reason'] == 'client_exit',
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
    if saturated:
        verify_terminal_decision(root, report)
        report = completed_prefix(report)
        expected = manifest['loaded_boxes']
        require(type(expected) is int and expected >= 1, 'BOX_COUNT')
    elif stepped:
        count = manifest.get('box_count', 1)
        require(type(count) is int and count >= 1 and (manifest['engine'] == 'mujoco' or count <= 6),
                'BOX_COUNT')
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
        verify_newton_cycles(root, attempts, manifest)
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
