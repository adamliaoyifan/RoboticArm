"""PR12a per-box live-decision audit: legacy parity, per-box indexing and rejections.

Genuine archives are located by environment override with the known evidence
paths as defaults; tests skip when the archive is absent. No simulation runs.
Run with the project interpreter after sourcing scripts/setup/env.sh and
install/local_setup.bash.
"""
import gzip
import importlib.util
import json
import os
import shutil
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest
from rclpy.serialization import deserialize_message, serialize_message

from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import PrepareJointOperationV2

WORKSPACE = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    'verify_live_decision', WORKSPACE/'scripts'/'production'/'verify_live_decision.py')
vld = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(vld)

SINGLE = Path(os.environ.get('ELFIN_VERIFY_ARCHIVE_SINGLE') or
              '/home/adamliao/work/elfin_humble_ws/docs/status/evidence/live_decision/'
              '20261214/cases/run08')
VERTICAL = Path(os.environ.get('ELFIN_VERIFY_ARCHIVE_VERTICAL') or
                '/home/adamliao/work/elfin_humble_ws/docs/status/evidence/live_decision/'
                'vertical1214/final1/cases/S')

needs_single = pytest.mark.skipif(not SINGLE.exists(), reason='single-box archive not present')
needs_vertical = pytest.mark.skipif(not VERTICAL.exists(), reason='V3 archive not present')


def legacy_certificate(folder, issued):
    """The base-65dd13de certificate scan, kept verbatim for field parity."""
    from luggage_msgs.srv import ValidateRouteV2
    pending = None
    for line in (folder/'boundaries.jsonl').read_text().splitlines():
        entry = json.loads(line)
        kind = entry['boundary']
        if kind not in ('certification_request', 'certification_response'):
            continue
        stored = (folder/entry['file']).read_bytes()
        raw = gzip.decompress(stored) if entry['encoding'] == 'gzip' else stored
        vld.require(vld.sha256(stored) == entry['stored_sha256'] and
                    vld.sha256(raw) == entry['sha256'], 'CERTIFICATE_CAPTURE')
        if kind == 'certification_request':
            pending = raw
            continue
        vld.require(pending is not None, 'MISSING_CERTIFICATION_REQUEST')
        if vld.sha256(pending + raw) != issued.certificate_id:
            pending = None
            continue
        query = deserialize_message(pending, ValidateRouteV2.Request)
        receipt = deserialize_message(raw, ValidateRouteV2.Response)
        identity = issued.identity
        vld.require(query.request_id.startswith(identity.request_id + ':cert:rpc:') and
                    receipt.request_id == query.request_id and query.scene_revision == identity.scene_revision and
                    receipt.model_sha256 == identity.model_sha256 and receipt.scene_digest == query.scene_digest and
                    receipt.route_digest == query.route_digest and receipt.result == 0 and receipt.all_valid and
                    len(receipt.leg_results) == len(issued.legs), 'CERTIFICATE_IDENTITY')
        query.request_id = identity.request_id
        vld.require(vld.route_legs(query, identity) == issued.legs, 'CERTIFIED_KNOTS')
        for leg, result in zip(query.legs, receipt.leg_results):
            vld.require(leg.edge_id == result.edge_id and result.valid and not result.reason and
                        result.first_invalid_sample == result.n_samples == leg.n_samples and leg.n_samples > 0,
                        'CERTIFIED_SAMPLES')
        return sum(leg.n_samples for leg in query.legs)
    raise ValueError('MISSING_NATIVE_CERTIFICATE')


def legacy_audit(root):
    """The base-65dd13de single-box audit, kept verbatim for field parity."""
    from dataclasses import asdict
    from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
    from luggage_mapping.source import map_source_from_message
    from luggage_decision_tools.live import checked_route, same_pose, check_binding
    from luggage_planning.joint_operation.adapters import operation_plan_from_message
    from luggage_planning.joint_operation.contracts import OperationIdentity
    driver = root/'driver'
    runtime = root/'runtime'
    def read(folder, name):
        return json.loads((folder/name).read_bytes())
    def message(name, schema):
        path = vld.single(driver, '*_'+name+'.cdr')
        raw = path.read_bytes()
        record, = [x for x in report['records'] if x['file'] == path.name]
        vld.require(vld.sha256(raw) == record['sha256'], 'CDR_DIGEST_'+name)
        return deserialize_message(raw, schema)
    report = read(driver, 'manifest.json')
    launch = read(runtime, 'launch.json')
    config = launch['resolved']
    vld.require(str(config['operation_cpp_decision']).lower() == 'true' and
                config['occupancy_backend'] == 'observer', 'PROFILE')
    request = message('prepare_request', PrepareJointOperationV2.Request)
    response = message('prepare_response', PrepareJointOperationV2.Response)
    vld.require(response.success, response.reason)
    plan = response.plan
    folder = runtime/'prepare'/'cpp'/vld.sha256(request.request_id.encode())
    ids = read(folder, 'identity.json')
    original = OperationIdentity(**ids['operation'])
    source = ids['source']
    vld.require(original.request_id == plan.request_id == request.request_id and
                original.observation_id == plan.observation_id == request.observation_id and
                original.model_sha256 == launch['model_sha256'] == plan.model_sha256 and
                original.scene_revision == launch['scene_revision'] == source['scene_revision'] == plan.scene_revision and
                original.geometry_hash == plan.geometry_hash == request.geometry_hash == source['geometry_hash'] and
                original.map_revision == source['map_revision'] == request.expected_map_revision and
                source['producer'] == 'observer' and source['epoch'] == request.expected_map_epoch, 'WORLD_BINDING')
    current = OperationIdentity(**{k:getattr(plan,k) for k in asdict(original)})
    issued = operation_plan_from_message(plan, current, plan.plan_digest)
    result = read(folder, 'result.json')
    scene = vld.sha256((folder/'scene.cdr').read_bytes())
    legs = checked_route((folder/'draft.cdr').read_bytes(), result, original, scene)
    vld.require(legs == issued.legs and result['complete'] and
                issued.candidate_id and issued.certificate_id, 'ISSUED_ROUTE_MISMATCH')
    check_binding(issued, result['selected'])
    samples = legacy_certificate(runtime/'prepare', issued)
    goal = message('execute_goal', ExecuteJointOperationV2.Goal)
    vld.require(goal.plan == plan, 'EXECUTION_HANDOFF')
    execution = vld.single(runtime/'execution', '*_'+plan.plan_digest[:16])
    def events(name):
        return [json.loads(gzip.decompress(f.read_bytes()))
                for f in sorted(execution.glob('*_'+name+'.json.gz'))]
    vld.verify_vertical_binding(launch, read(folder, 'input.json'), result, issued, events)
    stages = events('stage')
    vld.require(stages and stages[0]['stage'] == 'ADMITTING_PREPARED_PLAN' and
                all(s['plan_digest'] == plan.plan_digest for s in stages[1:]), 'FOREIGN_PLAN')
    outcomes = events('strict_motion_outcome')
    vld.require([s['index'] for s in outcomes if s['success'] and s['terminal']] == list(range(6)), 'MOTION')
    action = message('execute_result', ExecuteJointOperationV2.Impl.GetResultService.Response)
    result = action.result
    vld.require(action.status == 4 and result.success and result.motion_terminal and
                not result.may_have_payload and result.outcome == 'COMPLETE', 'EXECUTION_RESULT')
    final = map_source_from_message(result.final_map_source)
    journal = read(runtime, 'operation_state.json')
    transaction = journal['cargo_transaction']
    cargo = PlacedGeometry.from_record(transaction['authority'])
    acquired = vld.OperationMapSource(**source)
    published = vld.OperationMapSource(**transaction['source'])
    vld.require_source_progress(acquired, published)
    vld.require_source_progress(published, final)
    vld.require(journal['active'] is None and transaction['stage'] == 'scene_verified' and
                transaction['outcome'] == 'matched' and transaction['controller_terminal'] and
                transaction['operation_id'] == plan.plan_digest and
                cargo.state_digest() == transaction['state_digest'] and
                cargo.geometry.object_id == 'joint-operation-placed:'+plan.plan_digest and
                cargo.geometry.measurement_id == plan.observation_id and
                cargo.geometry.phase in ('placed_retained','settled') and
                cargo.frame_id == 'container_link' and final.map_revision > plan.map_revision, 'CARGO_COMMIT')
    container = vld.Transform(transaction['container_translation'], transaction['container_quaternion_xyzw'])
    target = vld.Transform(cargo.nominal_translation, cargo.nominal_quaternion_xyzw)
    admission = events('settled_box_admission')[-1]
    verdict = admission['verdict']
    vld.require(verdict['accepted'] and verdict['nominal_target_matches'] and
                vld.same_pose(vld.Transform(**verdict['requested_slot']), issued.world_from_settled_box) and
                vld.same_pose(container.compose(target), vld.Transform(**verdict['bound_released_target'])) and
                admission['geometry_digest'] == cargo.geometry.measurement_geometry_digest, 'CARGO_POSE')
    transition = events('cargo_geometry_transition')[-1]
    vld.require(transition['state_digest'] == cargo.state_digest() and
                plan.map_revision < transition['map_revision'] <= final.map_revision, 'MAP_COMMIT')
    coverage = events('explore_coverage') or events('observed_release')
    top = coverage[-1]
    vld.require(top['accepted'] and top['observed_ratio'] >= top['min_observed_ratio'] and
                final.last_integrated_stamp_ns > events('observed_release')[-1]['release_stamp_ns'], 'FRESH_TOP')
    completed, = report['completed_boxes']
    vld.require(completed['success'] and completed['plan_digest'] == plan.plan_digest and
                completed['map_revision'] == final.map_revision and completed['map_epoch'] == final.epoch, 'FINAL_MAP')
    cycle, = report['cycles']
    receipt = cycle['box_receipt']
    vld.require(cycle['request_id'] == plan.request_id and receipt['receipt_id'] == plan.plan_digest and
                receipt['disposition'] == 'LOADED' and receipt['reason'] == 'FULL_CYCLE_CONFIRMED' and
                all(receipt[k] for k in ('physical_placed', 'withdrawal_confirmed', 'observation_confirmed',
                                         'motion_terminal', 'empty_confirmed')) and
                tuple(receipt['measured_dimensions']) == cargo.geometry.nominal_dimensions_wdh, 'BOX_RECEIPT')
    manifest = read(root, 'manifest.json')
    vld.require(report['size_source'] == 'measured' and len(report['completed_boxes']) == 1 and
                manifest['capture_complete'] and not manifest['residuals_after'] and
                manifest['outcome'] == report['outcome'] == 'FULL_CYCLE_PASS' and
                any(s['stage']=='return_pick_ready' and s['outcome']=='pass' for s in report['stages']), 'FULL_CYCLE')
    return dict(request=plan.request_id, plan=plan.plan_digest, revision=plan.map_revision,
                top_ratio=top['observed_ratio'], commit_revision=transition['map_revision'],
                final_revision=final.map_revision, cargo_phase=cargo.geometry.phase,
                certificate=plan.certificate_id, certified_samples=samples, elapsed_s=response.elapsed_s,
                stages=[s['stage'] for s in stages], legs=[leg.name for leg in legs])


def prune_archive(src, dst):
    """Copy only the files the audit reads, so mutation fixtures stay small."""
    (dst/'driver').mkdir(parents=True)
    report = json.loads((src/'driver'/'manifest.json').read_bytes())
    shutil.copy(src/'driver'/'manifest.json', dst/'driver'/'manifest.json')
    for row in report['records']:
        if any(pattern.search(row['file']) for pattern in
               (vld.PREPARE_REQUEST_RE, vld.PREPARE_RESPONSE_RE, vld.EXECUTE_GOAL_RE, vld.EXECUTE_RESULT_RE)):
            shutil.copy(src/'driver'/row['file'], dst/'driver'/row['file'])
    shutil.copy(src/'manifest.json', dst/'manifest.json')
    (dst/'runtime').mkdir()
    shutil.copy(src/'runtime'/'launch.json', dst/'runtime'/'launch.json')
    shutil.copy(src/'runtime'/'operation_state.json', dst/'runtime'/'operation_state.json')
    shutil.copytree(src/'runtime'/'prepare'/'cpp', dst/'runtime'/'prepare'/'cpp')
    shutil.copy(src/'runtime'/'prepare'/'boundaries.jsonl', dst/'runtime'/'prepare'/'boundaries.jsonl')
    for line in (src/'runtime'/'prepare'/'boundaries.jsonl').read_text().splitlines():
        entry = json.loads(line)
        target = dst/'runtime'/'prepare'/entry['file']
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(src/'runtime'/'prepare'/entry['file'], target)
    shutil.copytree(src/'runtime'/'execution', dst/'runtime'/'execution')
    return dst


def edit_manifest(root, relative, mutate):
    path = root/relative
    data = json.loads(path.read_bytes())
    mutate(data)
    path.write_text(json.dumps(data, indent=2)+'\n')


def append_stray_prepare_pair(driver, report, rid):
    """Append a complete but unbound prepare pair with a foreign request id."""
    request_row, = [row for row in report['records'] if row['file'].endswith('_prepare_request.cdr')]
    response_row, = [row for row in report['records'] if row['file'].endswith('_prepare_response.cdr')]
    stray_request = deserialize_message((driver/request_row['file']).read_bytes(), PrepareJointOperationV2.Request)
    stray_request.request_id = rid
    raw = serialize_message(stray_request)
    (driver/'9000_prepare_request.cdr').write_bytes(raw)
    report['records'].append(dict(request_row, file='9000_prepare_request.cdr', sha256=vld.sha256(raw)))
    stray_response = deserialize_message((driver/response_row['file']).read_bytes(), PrepareJointOperationV2.Response)
    stray_response.plan.request_id = rid
    raw = serialize_message(stray_response)
    (driver/'9001_prepare_response.cdr').write_bytes(raw)
    report['records'].append(dict(response_row, file='9001_prepare_response.cdr', sha256=vld.sha256(raw)))


def write_cdr(driver, name, message, records):
    raw = serialize_message(message)
    path = driver/('%04d_%s' % (len(records), name))
    path.write_bytes(raw)
    records.append(dict(file=path.name, sha256=vld.sha256(raw)))
    return path


def make_request(rid, revision=1):
    message = PrepareJointOperationV2.Request()
    message.request_id = rid
    message.expected_map_revision = revision
    message.expected_map_epoch = '1'
    return message


def make_response(rid, digest, revision=1):
    message = PrepareJointOperationV2.Response()
    message.success = True
    message.reason = 'PLAN_READY'
    message.plan.request_id = rid
    message.plan.plan_digest = digest
    message.plan.map_revision = revision
    return message


def make_goal(rid, digest):
    message = ExecuteJointOperationV2.Goal()
    message.plan.request_id = rid
    message.plan.plan_digest = digest
    return message


def make_result():
    message = ExecuteJointOperationV2.Impl.GetResultService.Response()
    message.status = 4
    message.result.success = True
    return message


def synthetic_report(root, requests, responses, goals, results, cycles, completed):
    driver = root/'driver'
    driver.mkdir(parents=True)
    records = []
    for message in requests:
        write_cdr(driver, 'prepare_request.cdr', message, records)
    for message in responses:
        write_cdr(driver, 'prepare_response.cdr', message, records)
    for message in goals:
        write_cdr(driver, 'execute_goal.cdr', message, records)
    for message in results:
        write_cdr(driver, 'execute_result.cdr', message, records)
    return dict(records=records, cycles=cycles, completed_boxes=completed, stages=[],
                size_source='measured', outcome='FULL_CYCLE_PASS')


def cycle_row(index, rid, digest):
    return dict(index=index, prefix='', status='complete', placed=True, request_id=rid,
                plan_digest=digest, box_receipt=dict(receipt_id=digest, disposition='LOADED'))


# ---------------------------------------------------------------- indexing units

def test_index_counts_mismatch(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [], [], [],
                              [cycle_row(1, 'r1', 'd1')], [dict(index=1)])
    with pytest.raises(ValueError, match='PREPARE_PAIR_COUNT'):
        vld.index_cycles(tmp_path, report, 1)


def test_execute_counts_mismatch(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [make_response('r1', 'd1')],
                              [], [make_result()],
                              [cycle_row(1, 'r1', 'd1')], [dict(index=1)])
    with pytest.raises(ValueError, match='EXECUTE_PAIR_COUNT'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_cdr_reuse(tmp_path):
    report = synthetic_report(tmp_path,
                              [make_request('r1'), make_request('r1')],
                              [make_response('r1', 'd1'), make_response('r1', 'd1')],
                              [make_goal('r1', 'd1')], [make_result()],
                              [cycle_row(1, 'r1', 'd1')], [dict(index=1)])
    with pytest.raises(ValueError, match='CDR_REUSE:r1'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_missing_box_prepare(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [make_response('r1', 'd1')],
                              [make_goal('r1', 'd1')], [make_result()],
                              [dict(index=1, prefix='', status='complete', plan_digest='d1',
                                    box_receipt={})], [dict(index=1)])
    with pytest.raises(ValueError, match='MISSING_BOX_PREPARE:1'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_missing_box_execute(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [make_response('r1', 'd1')],
                              [], [],
                              [cycle_row(1, 'r1', 'd1')], [dict(index=1)])
    with pytest.raises(ValueError, match='MISSING_BOX_EXECUTE:1'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_unbound_execute(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [make_response('r1', 'd1')],
                              [make_goal('r1', 'other')], [make_result()],
                              [cycle_row(1, 'r1', 'd1')], [dict(index=1)])
    with pytest.raises(ValueError, match='MISSING_BOX_EXECUTE:1'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_duplicate_goal_digest(tmp_path):
    report = synthetic_report(tmp_path,
                              [make_request('r1'), make_request('r2')],
                              [make_response('r1', 'd1'), make_response('r2', 'd1')],
                              [make_goal('r1', 'd1'), make_goal('r2', 'd1')],
                              [make_result(), make_result()],
                              [cycle_row(1, 'r1', 'd1'), cycle_row(2, 'r2', 'd1')],
                              [dict(index=1), dict(index=2)])
    with pytest.raises(ValueError, match='CDR_REUSE:d1'):
        vld.index_cycles(tmp_path, report, 2)


def test_index_goal_cycle_request_mismatch(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [make_response('r1', 'd1')],
                              [make_goal('other', 'd1')], [make_result()],
                              [cycle_row(1, 'r1', 'd1')], [dict(index=1)])
    with pytest.raises(ValueError, match='EXECUTION_HANDOFF'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_box_sequence_gap(tmp_path):
    report = synthetic_report(tmp_path, [make_request('r1')], [make_response('r1', 'd1')],
                              [make_goal('r1', 'd1')], [make_result()],
                              [cycle_row(2, 'r1', 'd1')], [dict(index=2)])
    with pytest.raises(ValueError, match='BOX_SEQUENCE'):
        vld.index_cycles(tmp_path, report, 1)


def test_index_binds_two_cycles(tmp_path):
    report = synthetic_report(tmp_path,
                              [make_request('r1'), make_request('r2')],
                              [make_response('r1', 'd1'), make_response('r2', 'd2')],
                              [make_goal('r1', 'd1'), make_goal('r2', 'd2')],
                              [make_result(), make_result()],
                              [cycle_row(1, 'r1', 'd1'), cycle_row(2, 'r2', 'd2')],
                              [dict(index=1), dict(index=2)])
    attempts = vld.index_cycles(tmp_path, report, 2)
    assert [a['cycle']['request_id'] for a in attempts] == ['r1', 'r2']
    assert attempts[0]['execute']['goal'].plan.plan_digest == 'd1'
    assert attempts[1]['execute']['result_file'].endswith('_execute_result.cdr')


# ---------------------------------------------------------------- pure helpers

def test_box_sequence_accepts_progress():
    vld.check_box_sequence([
        dict(final_source=SimpleNamespace(epoch='1', map_revision=10), plan=SimpleNamespace(map_revision=5)),
        dict(final_source=SimpleNamespace(epoch='1', map_revision=20), plan=SimpleNamespace(map_revision=12)),
    ])


def test_box_sequence_rejects_stale_map():
    with pytest.raises(ValueError, match='STALE_MAP'):
        vld.check_box_sequence([
            dict(final_source=SimpleNamespace(epoch='1', map_revision=10), plan=SimpleNamespace(map_revision=5)),
            dict(final_source=SimpleNamespace(epoch='1', map_revision=20), plan=SimpleNamespace(map_revision=9)),
        ])


def test_box_sequence_rejects_epoch_change():
    with pytest.raises(ValueError, match='STALE_MAP_EPOCH'):
        vld.check_box_sequence([
            dict(final_source=SimpleNamespace(epoch='1', map_revision=10), plan=SimpleNamespace(map_revision=5)),
            dict(final_source=SimpleNamespace(epoch='2', map_revision=20), plan=SimpleNamespace(map_revision=12)),
        ])


@pytest.mark.parametrize('count', [2, 3, 6])
def test_latest_transaction_retains_only_one_prior_publication(count):
    latest = dict(operation_id='last', prior_transaction=dict(operation_id='last'))
    assert vld.latest_transaction({'cargo_transaction': latest}, count) is latest


@pytest.mark.parametrize('current', [None, {}, {'prior_transaction': 'invalid'}])
def test_multi_box_missing_publication_rejected(current):
    with pytest.raises(ValueError, match='CARGO_JOURNAL_CHAIN'):
        vld.latest_transaction({'cargo_transaction': current}, 3)


# ---------------------------------------------------------------- archive fixtures

@pytest.fixture(scope='session')
def pruned_single(tmp_path_factory):
    dst = tmp_path_factory.mktemp('pruned')/'single'
    return prune_archive(SINGLE, dst)


@pytest.fixture
def fixture(pruned_single, tmp_path):
    dst = tmp_path/'case'
    shutil.copytree(pruned_single, dst)
    return dst


@needs_single
def test_pruned_fixture_audits_clean(fixture):
    summary = vld.audit(fixture)
    assert summary['plan'] and summary['certificate']
    assert summary['legs'] == ['align', 'pick_contact', 'pick_lift', 'carry',
                               'place_release', 'place_retreat']


@needs_single
def test_single_box_matches_legacy_field_for_field(fixture):
    assert vld.audit(fixture) == legacy_audit(fixture)


@needs_vertical
def test_v3_archive_audits(tmp_path):
    dst = prune_archive(VERTICAL, tmp_path/'vertical')
    summary = vld.audit(dst)
    assert summary['plan']


@needs_vertical
def test_vertical_policy_swap_rejected(tmp_path):
    dst = prune_archive(VERTICAL, tmp_path/'vertical')
    def swap(launch):
        launch['vertical_policy']['digest'] = '0'*64
    edit_manifest(dst, 'runtime/launch.json', swap)
    with pytest.raises(ValueError, match='VERTICAL_INPUT_MISMATCH'):
        vld.audit(dst)


# Launch digests from C3 and W1 R05, independent of the installed policy.
VERTICAL_DIGEST = {
    1: '4b87d6a7ddd5882e53b539daee8a16739af8fc7ff68bec281c934e505a5ebb48',
    2: 'e012bcf59910f138e47d924a4a1eee4fba8f644630b0435dbe00e49ccfd5d06e',
}
DROP = 'max_combined_release_drop_m'


@pytest.mark.skipif(not os.getenv('NEWTON_HISTORY'), reason='requires archived NEWTON_HISTORY')
@pytest.mark.parametrize('version,case', [
    (1, '19-architecture/eb438740/C3'),
    (2, '../sim-mainline/w1_capacity_10r.20261223_f58c67d8/R05')])
def test_vertical_first_completed_box(version, case):
    runtime = Path(os.environ['NEWTON_HISTORY'])/case/'world/operation'
    driver = runtime/'driver'
    report = json.loads((driver/'manifest.json').read_bytes())
    cycle = report['cycles'][0]
    folder = runtime/'prepare/cpp'/vld.sha256(cycle['request_id'].encode())
    response, = [r for r in report['records'] if r['file'] in cycle['prepare_records']
                 and r['file'].endswith('_prepare_response.cdr')]
    plan = vld.load_cdr(driver/response['file'], response, PrepareJointOperationV2.Response).plan
    keys = json.loads((folder/'identity.json').read_bytes())['operation']
    identity = vld.OperationIdentity(**{k: getattr(plan, k) for k in keys})
    issued = vld.operation_plan_from_message(plan, identity, cycle['plan_digest'])
    execution = vld.single(runtime/'execution', '*_'+plan.plan_digest[:16])
    event = json.loads(gzip.decompress(vld.single(execution, '*_vertical_selection.json.gz').read_bytes()))
    launch = json.loads((runtime/'launch.json').read_bytes())
    data = json.loads((folder/'input.json').read_bytes())
    result = json.loads((folder/'result.json').read_bytes())
    assert event['policy_digest'] == VERTICAL_DIGEST[version]
    assert vld.verify_vertical_binding(launch, data, result, issued, lambda name: [event]) == event


@pytest.fixture(params=(1, 2), ids=('v1', 'v2'))
def vertical_case(request):
    version = request.param
    digest = VERTICAL_DIGEST[version]
    profiles = [dict(name=name, crossing_above_settled_m=height, entry_above_release_m=.02,
                     retreat_above_release_m=.02) for name, height in [('low', .01), ('lower', .005)]]
    vertical = dict(mode='adaptive', guide_family='adaptive',
                    release_gap_candidates_m=[.05, .015, .01], profiles=profiles)
    if version == 2:
        vertical[DROP] = .07
    collision = dict(collision_margin_m=0., vertical_collision_margin_m=0.)
    receipt = dict(version=version, source='builtin_adaptive', digest=digest, vertical=vertical,
                   collision=dict(collision, tool_arm_planning_margin_m=.002))
    launch = dict(vertical_policy=receipt, collision_policy=collision,
                  resolved=dict(operation_vertical_policy_file='builtin_adaptive'))
    origin = dict(translation=[0., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.])
    data = dict(vertical_policy=deepcopy(vertical), policy_digest=digest, tool_arm_planning_margin_m=.002,
                geometry=dict(world_from_container=origin))
    for row in data['vertical_policy']['profiles']:
        row.pop('name')
    chosen = dict(release_gap_m=.01, guide_id='p0', **data['vertical_policy']['profiles'][0])
    selected = dict(chosen_vertical=chosen, placement=dict(admissible_gaps_m=[.015, .01]))
    result = dict(policy_digest=digest, selected=selected)
    issued = SimpleNamespace(world_from_settled_box=vld.Transform(**origin),
                             world_from_place_box=vld.Transform([0., 0., .01], origin['quaternion_xyzw']))
    applied = [dict(policy_digest=digest, **chosen)]
    return launch, data, result, issued, applied


def test_vertical_replay_is_read_only_and_live_requires_v2(vertical_case, tmp_path):
    from luggage_planning.joint_operation.vertical_policy import resolve_runtime_policy

    launch, data, result, issued, applied = vertical_case
    before = deepcopy((launch, data, result, applied))
    assert vld.verify_vertical_binding(launch, data, result, issued, lambda name: applied) == applied[0]
    assert (launch, data, result, applied) == before
    receipt = launch['vertical_policy']
    path = tmp_path/'vertical.yaml'
    path.write_text(json.dumps({key: receipt[key] for key in ('version', 'vertical', 'collision')}))
    config = dict(operation_vertical_policy_file=str(path), operation_cpp_decision=True,
                  occupancy_backend='observer', operation_atlas_mode='disabled',
                  trajectory_postprocess_backend='off')
    if receipt['version'] == 1:
        with pytest.raises(ValueError, match='VERTICAL_POLICY_VERSION_UNSUPPORTED'):
            resolve_runtime_policy(config)
    else:
        assert resolve_runtime_policy(config).digest == receipt['digest']


@pytest.mark.parametrize('target', ['launch', 'input', 'result', 'execution', 'all'])
def test_vertical_rejects_other_version_digest(vertical_case, target):
    launch, data, result, issued, applied = vertical_case
    receipt = launch['vertical_policy']
    other = VERTICAL_DIGEST[3 - receipt['version']]
    for name, record, key in [('launch', receipt, 'digest'), ('input', data, 'policy_digest'),
                              ('result', result, 'policy_digest'), ('execution', applied[0], 'policy_digest')]:
        if target in (name, 'all'):
            record[key] = other
    with pytest.raises(ValueError):
        vld.verify_vertical_binding(launch, data, result, issued, lambda name: applied)


@pytest.mark.parametrize('change', [
    lambda r, d, s, a: r.pop('version'),
    lambda r, d, s, a: r.update(version=True),
    lambda r, d, s, a: r.update(version=1.0),
    lambda r, d, s, a: r.update(version='2'),
    lambda r, d, s, a: r.update(version=3),
    lambda r, d, s, a: r.pop('source'),
    lambda r, d, s, a: r.update(extra=0),
    lambda r, d, s, a: r['vertical'].pop('guide_family'),
    lambda r, d, s, a: r['vertical']['profiles'][0].pop('name'),
    lambda r, d, s, a: r['vertical']['profiles'][0].update(name='low '),
    lambda r, d, s, a: r['collision'].update(collision_margin_m=False),
    lambda r, d, s, a: d.pop('tool_arm_planning_margin_m'),
    lambda r, d, s, a: d['vertical_policy']['profiles'][0].update(name='low'),
    lambda r, d, s, a: s['selected'].pop('chosen_vertical'),
    lambda r, d, s, a: s['selected']['placement'].pop('admissible_gaps_m'),
    lambda r, d, s, a: s['selected']['placement'].update(admissible_gaps_m=[.05]),
    lambda r, d, s, a: s['selected']['chosen_vertical'].update(guide_id='p1'),
    lambda r, d, s, a: a.clear(),
    lambda r, d, s, a: a[0].update(guide_id='p1'),
], ids=['missing-version', 'bool', 'float', 'string', 'future', 'missing-source', 'extra-field',
        'missing-family', 'missing-name', 'padded-name', 'bool-margin', 'missing-margin',
        'named-kernel-profile', 'missing-choice', 'missing-gaps', 'excluded-gap', 'wrong-guide',
        'missing-execution', 'wrong-execution'])
def test_vertical_rejects_malformed_evidence(vertical_case, change):
    launch, data, result, issued, applied = vertical_case
    change(launch['vertical_policy'], data, result, applied)
    with pytest.raises(ValueError):
        vld.verify_vertical_binding(launch, data, result, issued, lambda name: applied)


@pytest.mark.parametrize('marker', ['engine', 'settlement'])
def test_vertical_current_evidence_requires_v2(vertical_case, marker):
    launch, data, result, issued, applied = vertical_case
    if marker == 'engine':
        launch['engine'] = 'mujoco'
    else:
        result['selected']['placement']['predicted_settlement_interval_m'] = [0., 0.]
    if launch['vertical_policy']['version'] == 1:
        with pytest.raises(ValueError, match='VERTICAL_POLICY_VERSION_UNSUPPORTED'):
            vld.verify_vertical_binding(launch, data, result, issued, lambda name: applied)
    else:
        assert vld.verify_vertical_binding(launch, data, result, issued, lambda name: applied) == applied[0]


def test_vertical_no_policy_cannot_hide_a_digest():
    receipt = dict(source='builtin_default', version=1,
                   digest='55ed586191fb48271261af0f2503d9f4ed2e4a7eac3a0364d102131e250015da',
                   vertical=dict(mode='legacy', guide_family='legacy', release_gap_candidates_m=[.05],
                                 profiles=[]),
                   collision=dict(tool_arm_planning_margin_m=.002, collision_margin_m=0.,
                                  vertical_collision_margin_m=0.))
    for launch in ({}, dict(vertical_policy=receipt)):
        assert vld.verify_vertical_binding(launch, {}, dict(selected={}), None, lambda name: []) is None
        with pytest.raises(ValueError, match='UNEXPECTED_VERTICAL_CHOICE'):
            vld.verify_vertical_binding(launch, {}, dict(selected={}, policy_digest=VERTICAL_DIGEST[1]),
                                        None, lambda name: [])
    receipt['vertical']['release_gap_candidates_m'] = [.01]
    with pytest.raises(ValueError):
        vld.verify_vertical_binding(dict(vertical_policy=receipt), {}, dict(selected={}), None, lambda name: [])


@pytest.mark.parametrize('target', ['receipt', 'input', 'both'])
def test_vertical_drop_field_is_version_specific(vertical_case, target):
    launch, data, result, issued, applied = vertical_case
    receipt = launch['vertical_policy']
    for name, vertical in [('receipt', receipt['vertical']), ('input', data['vertical_policy'])]:
        if target in (name, 'both'):
            if receipt['version'] == 1:
                vertical[DROP] = .07
            else:
                vertical.pop(DROP)
    with pytest.raises(ValueError):
        vld.verify_vertical_binding(launch, data, result, issued, lambda name: applied)


@needs_single
def test_missing_completed_box_rejected(fixture):
    def drop(report):
        report['completed_boxes'].clear()
    edit_manifest(fixture, 'driver/manifest.json', drop)
    with pytest.raises(ValueError, match='BOX_COUNT'):
        vld.audit(fixture)


@needs_single
def test_missing_cycle_request_rejected(fixture):
    def drop(report):
        del report['cycles'][0]['request_id']
    edit_manifest(fixture, 'driver/manifest.json', drop)
    with pytest.raises(ValueError, match='MISSING_BOX_PREPARE:1'):
        vld.audit(fixture)


@needs_single
def test_cdr_reuse_across_cycles_rejected(fixture):
    driver = fixture/'driver'
    report = json.loads((driver/'manifest.json').read_bytes())
    request_row, = [row for row in report['records'] if row['file'].endswith('_prepare_request.cdr')]
    response_row, = [row for row in report['records'] if row['file'].endswith('_prepare_response.cdr')]
    for row, copy_name in ((request_row, '9000_prepare_request.cdr'),
                           (response_row, '9001_prepare_response.cdr')):
        shutil.copy(driver/row['file'], driver/copy_name)
        report['records'].append(dict(row, file=copy_name))
    report['cycles'].append(dict(report['cycles'][0]))
    report['completed_boxes'].append(dict(report['completed_boxes'][0]))
    report['outcome'] = 'TWO_BOX_PASS'
    (driver/'manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    edit_manifest(fixture, 'manifest.json', lambda top: top.update(outcome='TWO_BOX_PASS'))
    with pytest.raises(ValueError, match='CDR_REUSE'):
        vld.audit(fixture)


@needs_single
def test_orphan_prepare_rejected(fixture):
    driver = fixture/'driver'
    report = json.loads((driver/'manifest.json').read_bytes())
    append_stray_prepare_pair(driver, report, 'observed-orphan')
    (driver/'manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    with pytest.raises(ValueError, match='UNBOUND_PREPARE'):
        vld.audit(fixture)


@needs_single
def test_missing_execute_pair_rejected(fixture):
    driver = fixture/'driver'
    def drop(report):
        report['records'] = [row for row in report['records']
                             if not row['file'].endswith(('_execute_goal.cdr', '_execute_result.cdr'))]
    edit_manifest(fixture, 'driver/manifest.json', drop)
    for name in ('_execute_goal.cdr', '_execute_result.cdr'):
        victim, = [path for path in driver.iterdir() if path.name.endswith(name)]
        victim.unlink()
    with pytest.raises(ValueError, match='MISSING_BOX_EXECUTE:1'):
        vld.audit(fixture)


@needs_single
def test_duplicate_certificate_pair_rejected(fixture):
    prepare = fixture/'runtime'/'prepare'
    entries = [json.loads(line) for line in (prepare/'boundaries.jsonl').read_text().splitlines()]
    request_entry, = [entry for entry in entries if entry['boundary'] == 'certification_request']
    response_entry, = [entry for entry in entries if entry['boundary'] == 'certification_response']
    copies = []
    for entry, suffix in ((request_entry, '.copy1'), (response_entry, '.copy2')):
        new_file = entry['file'] + suffix
        shutil.copy(prepare/entry['file'], prepare/new_file)
        copies.append(dict(entry, file=new_file))
    with (prepare/'boundaries.jsonl').open('a') as stream:
        for entry in copies:
            stream.write(json.dumps(entry)+'\n')
    with pytest.raises(ValueError, match='CERTIFICATE_REUSE'):
        vld.audit(fixture)


@needs_single
def test_unbound_certificate_rejected(fixture):
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_msgs.srv import ValidateRouteV2
    prepare = fixture/'runtime'/'prepare'
    entries = [json.loads(line) for line in (prepare/'boundaries.jsonl').read_text().splitlines()]
    request_entry, = [entry for entry in entries if entry['boundary'] == 'certification_request']
    stored = (prepare/request_entry['file']).read_bytes()
    raw = gzip.decompress(stored) if request_entry['encoding'] == 'gzip' else stored
    stray = deserialize_message(raw, ValidateRouteV2.Request)
    stray.request_id = 'observed-orphan:cert:rpc:0'
    orphan = serialize_message(stray)
    if request_entry['encoding'] == 'gzip':
        orphan = gzip.compress(orphan)
    new_file = request_entry['file'] + '.orphan'
    (prepare/new_file).write_bytes(orphan)
    new_entry = dict(request_entry, file=new_file,
                     stored_sha256=vld.sha256(orphan), sha256=vld.sha256(
                         gzip.decompress(orphan) if request_entry['encoding'] == 'gzip' else orphan))
    with (prepare/'boundaries.jsonl').open('a') as stream:
        stream.write(json.dumps(new_entry)+'\n')
    with pytest.raises(ValueError, match='UNBOUND_CERTIFICATE'):
        vld.audit(fixture)


@needs_single
def test_missing_certificate_response_rejected(fixture):
    prepare = fixture/'runtime'/'prepare'
    lines = (prepare/'boundaries.jsonl').read_text().splitlines()
    kept = [line for line in lines
            if json.loads(line)['boundary'] != 'certification_response']
    (prepare/'boundaries.jsonl').write_text('\n'.join(kept)+'\n')
    with pytest.raises(ValueError, match='MISSING_NATIVE_CERTIFICATE'):
        vld.audit(fixture)


@needs_single
def test_missing_box_receipt_localized(fixture):
    def drop(cycle):
        del cycle['box_receipt']
    edit_manifest(fixture, 'driver/manifest.json',
                  lambda report: drop(report['cycles'][0]))
    with pytest.raises(ValueError, match='MISSING_BOX_RECEIPT:1'):
        vld.audit(fixture)


@needs_single
def test_skipped_return_rejected(fixture):
    def poison(report):
        for stage in report['stages']:
            if stage['stage'] == 'return_pick_ready':
                stage['outcome'] = 'refused'
    edit_manifest(fixture, 'driver/manifest.json', poison)
    with pytest.raises(ValueError, match='RETURN_SKIPPED:1'):
        vld.audit(fixture)


@needs_single
def test_cargo_chain_gap_rejected(fixture):
    def drop_publication(journal):
        journal.pop('cargo_transaction', None)
    edit_manifest(fixture, 'runtime/operation_state.json', drop_publication)
    with pytest.raises(ValueError, match='CARGO_JOURNAL_CHAIN'):
        vld.audit(fixture)


@needs_single
def test_record_index_mismatch_rejected(fixture):
    def bind(cycle):
        cycle['prepare_records'] = ['not_a_real_record.cdr']
    edit_manifest(fixture, 'driver/manifest.json', lambda report: bind(report['cycles'][0]))
    with pytest.raises(ValueError, match='RECORD_INDEX_MISMATCH:1'):
        vld.audit(fixture)


@needs_single
def test_stale_second_cycle_rejected(tmp_path, pruned_single):
    dst = tmp_path/'two_cycle'
    shutil.copytree(pruned_single, dst)
    driver = dst/'driver'
    report = json.loads((driver/'manifest.json').read_bytes())
    stale_cycle = dict(report['cycles'][0], index=2, prefix='box2_', request_id='observed-stale')
    report['cycles'].append(stale_cycle)
    report['completed_boxes'].append(dict(report['completed_boxes'][0], index=2))
    report['outcome'] = 'TWO_BOX_PASS'
    append_stray_prepare_pair(driver, report, 'observed-stale')
    (driver/'manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    edit_manifest(dst, 'manifest.json', lambda top: top.update(outcome='TWO_BOX_PASS'))
    with pytest.raises(ValueError, match='MISSING_BOX_EXECUTE:2'):
        vld.audit(dst)


def test_two_box_actual_archive_and_missing_second_receipt(tmp_path):
    archive = Path(os.getenv('ELFIN_VERIFY_ARCHIVE_TWO', VERTICAL.parent/'G1'))
    if not archive.exists():
        pytest.skip('two-box vertical archive not installed')
    summaries = vld.audit(archive)['boxes']
    assert len(summaries) == 2 and summaries[0]['request'] != summaries[1]['request']
    # Keep the immutable archive untouched. Only the driver manifest is mutated.
    (tmp_path/'driver').mkdir()
    for name in ('runtime', 'manifest.json'):
        (tmp_path/name).symlink_to((archive/name).resolve())
    report = json.loads((archive/'driver/manifest.json').read_bytes())
    for file in (archive/'driver').glob('*.cdr'):
        (tmp_path/'driver'/file.name).symlink_to(file.resolve())
    report['cycles'][1].pop('box_receipt')
    (tmp_path/'driver/manifest.json').write_text(json.dumps(report))
    with pytest.raises(ValueError, match='MISSING_BOX_RECEIPT:2:'+summaries[1]['request']):
        vld.audit(tmp_path)


def test_newton_exposure_and_switch_binding(tmp_path):
    from luggage_msgs.msg import SuctionTopDomainV2

    def save(name, data):
        path = tmp_path/name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data))

    arrival = dict(model_name='one', generation=2)
    save('hello.json', dict(arrival=arrival, epoch=7))
    save('operation/driver/0020_pickup_acquisition_receipt.cdr',
         dict(selected_acquisition_complete=True, acquisition_stamp_ns=10))
    domain = SuctionTopDomainV2(valid=True, generation=2, instance_id='one', domain_sha256='d')
    domain.header.stamp.nanosec = 10
    (tmp_path/'operation/driver/0019_top_domain.cdr').write_bytes(serialize_message(domain))
    request = PrepareJointOperationV2.Request(generation=2, observation_id='d')
    request.detection.header = domain.header
    attempt = dict(request=request, cycle=dict(pickup_identity=dict(model_name='one', expected_generation=2)))
    pickup = dict(instance_id='one', generation=2, success=True,
                  rgb_stamp_ns=10, depth_stamp_ns=10, source_lower_bound_ns=5)
    save('pickup/current/manifest.json', pickup)
    save('camera.jsonl', dict(seq=1, exposure_ns=10, arrival=arrival, epoch=7))
    switches = []
    for seq, op, before, after in [(2, 'attach', 'empty', 'held'), (3, 'release', 'held', 'empty')]:
        switches.append(json.dumps(dict(seq=seq, before_mask=before, mask=after, gate='ok',
            switch=dict(seq=seq, epoch=7, arrival=arrival, operation=op, sim_ns=seq*10))))
    (tmp_path/'vacuum.jsonl').write_text('\n'.join(switches))
    (tmp_path/'lidar_frames.jsonl').write_text('\n'.join(
        json.dumps(dict(kind='frame', epoch=7, header_ns=t)) for t in (5, 40)))
    vld.verify_newton_cycle(tmp_path, attempt)
    (tmp_path/'vacuum.jsonl').write_text('\n'.join(reversed(switches)))
    with pytest.raises(ValueError, match='NEWTON_VACUUM'):
        vld.verify_newton_cycle(tmp_path, attempt)
    save('pickup/current/manifest.json', dict(pickup, source_lower_bound_ns=10))
    with pytest.raises(ValueError, match='NEWTON_EXPOSURE'):
        vld.verify_newton_cycle(tmp_path, attempt)


@pytest.mark.parametrize('field', ['digest', 'planning', 'release', 'admission'])
def test_ratio_binding_rejects_mixed_evidence(tmp_path, field):
    from luggage_description.operation_ratios import OperationRatios
    from luggage_planning.joint_operation.admission_replay import AdmissionReplayStore
    store = AdmissionReplayStore(tmp_path, request_id='box')
    ratios = OperationRatios(.8, .6)
    launch = dict(resolved=dict(min_support_ratio='.8', post_place_min_coverage_ratio='.6'),
                  operation_ratios_sha256=ratios.digest)
    ids = dict(operation={'request_id': 'box'}, operation_ratios_sha256=ratios.digest)
    inputs = dict(geometry={'min_support_ratio': .8})
    top = dict(min_observed_ratio=.6)

    def record(ratio):
        ref = store.put(dict(request_id='box', expected=dict(accepted=True),
                             inputs=dict(solver_params=dict(min_support_ratio=ratio))))
        (tmp_path/'branches.jsonl').write_text(json.dumps(dict(accepted=True, replay_sha256=ref)))

    record(.8)
    vld.verify_ratios(launch, ids, inputs, top, tmp_path)
    if field == 'digest':
        ids['operation_ratios_sha256'] = '0'*64
    elif field == 'planning':
        inputs['geometry']['min_support_ratio'] = .6
    elif field == 'release':
        top['min_observed_ratio'] = .8
    else:
        record(.6)
    with pytest.raises(ValueError, match='RATIO_BINDING'):
        vld.verify_ratios(launch, ids, inputs, top, tmp_path)


def test_newton_declared_size_cannot_pass_measured_audit(tmp_path):
    (tmp_path/'manifest.json').write_text(json.dumps(dict(
        engine='newton', sensors='both', start_authorized=True, size_source='eval_perfect_geometry',
        operation=dict(verdict='FULL_CYCLE_PASS'))))
    with pytest.raises(ValueError, match='NEWTON_EVAL_SIZE'):
        vld.audit(tmp_path)
