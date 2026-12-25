"""Audit a multi-box vertical planning case against its recorded CDR chain.

Migrates the portable dual-box checks from the archived audits
docs/status/evidence/live_decision/swarm-65c0e5b6/multi/audit.py (full
two-box pass) and repair-65c0e5b6/handoff12.py (completed prefix plus a
prepare-refused second attempt). The certificate, route and binding
primitives are reused from verify_live_decision; the case directory is the
only input, and every message is digest-checked against the driver
manifest before deserialization.

Verdicts: TWO_BOX_PASS requires every cycle to carry a verified
FULL_CYCLE_CONFIRMED receipt over distinct instances with consistent map
progress and placed-cargo chaining; INCOMPLETE reports honest unfinished
work such as a prepare refusal; BLOCKED reports missing archived samples;
any contradiction between records is a failure reason. Only TWO_BOX_PASS
exits zero.
"""
import argparse
from collections import Counter
from dataclasses import asdict
import gzip
import json
from pathlib import Path
import time

from rclpy.serialization import deserialize_message
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
from luggage_mapping.source import OperationMapSource, map_source_from_message
from luggage_planning.joint_operation.preparation_refresh import require_source_progress
from luggage_planning.placement_prior.contracts import Transform
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_decision_tools.live import LEG_NAMES, checked_route, same_pose, check_binding
from luggage_decision_tools.evidence import sha256
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OperationIdentity

from verify_live_decision import (
    index_certificates, require, single, verify_certificate, verify_vertical_binding,
)

STAGES = ('draft', 'native', 'issued', 'executed', 'settled', 'map')
AUDITED = ('FULL_CYCLE_CONFIRMED', 'PREPARE_REFUSED')


class Blocked(Exception):
    """Archived evidence the audit needs is absent."""


class _BoxFailure(Exception):
    def __init__(self, reason, stages):
        super().__init__(reason)
        self.reason = reason
        self.stages = stages


def read_json(folder, name):
    path = folder/name
    if not path.is_file():
        raise Blocked(f'MISSING_ARCHIVE:{path}')
    return json.loads(path.read_bytes())


def message(driver, report, name, schema, path):
    raw = path.read_bytes()
    record, = [x for x in report['records'] if x['file'] == path.name]
    require(sha256(raw) == record['sha256'], 'CDR_DIGEST_'+name)
    return deserialize_message(raw, schema)


def certificate_files(folder, pair):
    """Locate the exact CDR pair whose capture digests index_certificates verified."""
    request_digest, response_digest = map(sha256, pair)
    request_file = None
    for line in (folder/'boundaries.jsonl').read_text().splitlines():
        entry = json.loads(line)
        if entry['boundary'] == 'certification_request' and entry['sha256'] == request_digest:
            request_file = entry['file']
        elif request_file and entry['boundary'] == 'certification_response':
            require(entry['sha256'] == response_digest, 'CERTIFICATE_CAPTURE')
            return [request_file, entry['file']]
    raise ValueError('MISSING_NATIVE_CERTIFICATE')


def attempts_summary(result):
    attempts = result.get('attempts') or []
    histogram = Counter()
    candidates = set()
    for attempt in attempts:
        leg = attempt.get('failed_leg_index')
        reason = attempt.get('reason') or 'UNKNOWN'
        histogram[(leg, reason)] += 1
        placement = attempt.get('placement')
        candidates.add(json.dumps(placement, sort_keys=True))
    return dict(total=len(attempts), candidates=len(candidates),
                rejections=[dict(leg_index=leg,
                                 leg_name=LEG_NAMES[leg] if leg in range(len(LEG_NAMES)) else None,
                                 reason=reason, count=count)
                            for (leg, reason), count in sorted(histogram.items(),
                                key=lambda kv: (kv[0][0] is None, kv[0][0] or 0, kv[0][1]))])


def box_inputs(folder):
    data = read_json(folder, 'input.json')
    geometry = data['geometry']
    # cargo_scene_sha256 is exported only when the scene carries placed cargo.
    placed = {p['id']: p['collision']['digest'] for p in geometry['placed']}
    summary = dict(instance=data['boxes'][0]['id'], placed=placed,
                   cargo_scene_sha256=geometry.get('cargo_scene_sha256') if placed else None,
                   scene_sha256=sha256((folder/'scene.cdr').read_bytes()))
    return summary, data


def audit_prepared(root, report, i, cycle, request_path, response_path, goal_path, result_path,
                   last_prepared, launch, certificates):
    """Full audit of one prepared cycle, migrated from the swarm audit."""
    driver = root/'driver'
    runtime = root/'runtime'
    stages = {}
    summary = data = cargo = result = None
    try:
        request = message(driver, report, 'prepare_request', PrepareJointOperationV2.Request, request_path)
        response = message(driver, report, 'prepare_response', PrepareJointOperationV2.Response, response_path)
        require(response.success, 'PREPARE_REFUSED:'+response.reason)
        require(response.reason == 'PLAN_READY', 'PREPARE_REASON:'+response.reason)
        plan = response.plan
        folder = runtime/'prepare'/'cpp'/sha256(request.request_id.encode())
        if not folder.is_dir():
            raise Blocked(f'MISSING_ARCHIVE:{folder}')
        ids = read_json(folder, 'identity.json')
        original = OperationIdentity(**ids['operation'])
        source = ids['source']
        require(original.request_id == plan.request_id == request.request_id and
                original.observation_id == plan.observation_id == request.observation_id and
                original.model_sha256 == launch['model_sha256'] == plan.model_sha256 and
                original.scene_revision == launch['scene_revision'] == source['scene_revision'] == plan.scene_revision and
                original.geometry_hash == plan.geometry_hash == request.geometry_hash == source['geometry_hash'] and
                original.map_revision == source['map_revision'] == request.expected_map_revision and
                source['producer'] == 'observer' and source['epoch'] == request.expected_map_epoch, 'WORLD_BINDING')
        current = OperationIdentity(**{key: getattr(plan, key) for key in asdict(original)})
        issued = operation_plan_from_message(plan, current, plan.plan_digest)
        summary, data = box_inputs(folder)
        result = read_json(folder, 'result.json')
        legs = checked_route((folder/'draft.cdr').read_bytes(), result, original, summary['scene_sha256'])
        stages['draft'] = dict(ok=True, complete=result.get('complete'))
        require(legs == issued.legs and result['complete'] and
                issued.candidate_id and issued.certificate_id, 'ISSUED_ROUTE_MISMATCH')
        check_binding(issued, result['selected'])
        stages['issued'] = dict(ok=True, candidate_id=issued.candidate_id)
        pair = certificates.get(issued.certificate_id)
        samples = verify_certificate(issued, certificates)
        files = certificate_files(runtime/'prepare', pair)
        stages['native'] = dict(ok=True, samples=samples, certificate_files=files)
        goal = message(driver, report, 'execute_goal', ExecuteJointOperationV2.Goal, goal_path)
        require(goal.plan == plan, 'EXECUTION_HANDOFF')
        execution = single(runtime/'execution', '*_'+plan.plan_digest[:16])

        def events(name):
            return [json.loads(gzip.decompress(f.read_bytes()))
                    for f in sorted(execution.glob('*_'+name+'.json.gz'))]
        stages['issued']['vertical'] = verify_vertical_binding(launch, data, result, issued, events)
        stage_events = events('stage')
        require(stage_events and stage_events[0]['stage'] == 'ADMITTING_PREPARED_PLAN' and
                all(s['plan_digest'] == plan.plan_digest for s in stage_events[1:]), 'FOREIGN_PLAN')
        outcomes = events('strict_motion_outcome')
        require([s['index'] for s in outcomes if s['success'] and s['terminal']] == list(range(6)), 'MOTION')
        action = message(driver, report, 'execute_result',
                         ExecuteJointOperationV2.Impl.GetResultService.Response, result_path)
        action_result = action.result
        if not action_result.success:
            stages['executed'] = dict(ok=False, reason=action_result.reason,
                                      terminal=action_result.motion_terminal)
        require(action.status == 4 and action_result.success and action_result.motion_terminal and
                not action_result.may_have_payload and action_result.outcome == 'COMPLETE', 'EXECUTION_RESULT')
        stages['executed'] = dict(ok=True, legs=[leg.name for leg in legs])
        final = map_source_from_message(action_result.final_map_source)
        acquired = OperationMapSource(**source)
        require_source_progress(acquired, final)
        journal = read_json(runtime, 'operation_state.json')
        transitions = events('cargo_geometry_transition')
        require(transitions, 'CARGO_COMMIT')
        transition = transitions[-1]
        cargo = PlacedGeometry.from_record(transition['authority'])
        if last_prepared:
            transaction = journal['cargo_transaction']
            published = OperationMapSource(**transaction['source'])
            require_source_progress(acquired, published)
            require_source_progress(published, final)
            require(journal['active'] is None and transaction['stage'] == 'scene_verified' and
                    transaction['outcome'] == 'matched' and transaction['controller_terminal'] and
                    transaction['operation_id'] == plan.plan_digest and
                    cargo.state_digest() == transaction['state_digest'], 'LAST_JOURNAL')
        require(cargo.geometry.object_id == 'joint-operation-placed:'+plan.plan_digest and
                cargo.geometry.measurement_id == plan.observation_id and
                cargo.geometry.phase in ('placed_retained', 'settled') and
                cargo.frame_id == 'container_link' and final.map_revision > plan.map_revision, 'CARGO_COMMIT')
        container = Transform(**data['geometry']['world_from_container'])
        target = Transform(cargo.nominal_translation, cargo.nominal_quaternion_xyzw)
        # After contact the executor binds a measured attachment. Its FK at
        # release can differ from the nominal target used before pickup.
        admissions = events('settled_box_admission')
        require(admissions, 'CARGO_POSE')
        verdict = admissions[-1]['verdict']
        require(verdict['accepted'] and verdict['nominal_target_matches'] and
                same_pose(Transform(**verdict['requested_slot']), issued.world_from_settled_box) and
                same_pose(container.compose(target), Transform(**verdict['bound_released_target'])) and
                admissions[-1]['geometry_digest'] == cargo.geometry.measurement_geometry_digest, 'CARGO_POSE')
        cargo_digest = transition['authority']['geometry']['digest']
        stages['settled'] = dict(ok=True, cargo_phase=cargo.geometry.phase, cargo_digest=cargo_digest)
        require(transition['state_digest'] == cargo.state_digest() and
                plan.map_revision < transition['map_revision'] <= final.map_revision, 'MAP_COMMIT')
        coverage = events('explore_coverage') or events('observed_release')
        require(coverage and events('observed_release'), 'FRESH_TOP')
        top = coverage[-1]
        require(top['accepted'] and top['observed_ratio'] >= top['min_observed_ratio'] and
                final.last_integrated_stamp_ns > events('observed_release')[-1]['release_stamp_ns'], 'FRESH_TOP')
        completed = [entry for entry in report['completed_boxes'] if entry['plan_digest'] == plan.plan_digest]
        require(len(completed) == 1, 'COMPLETED_INDEX')
        completed = completed[0]
        require(completed['success'] and completed['map_revision'] == final.map_revision and
                completed['map_epoch'] == final.epoch, 'FINAL_MAP')
        receipt = cycle['box_receipt']
        require(cycle['request_id'] == plan.request_id and receipt['receipt_id'] == plan.plan_digest and
                receipt['disposition'] == 'LOADED' and receipt['reason'] == 'FULL_CYCLE_CONFIRMED' and
                cycle.get('size_source') == 'measured' and
                all(receipt[key] for key in ('physical_placed', 'withdrawal_confirmed', 'observation_confirmed',
                                             'motion_terminal', 'empty_confirmed')) and
                tuple(receipt['measured_dimensions']) == cargo.geometry.nominal_dimensions_wdh, 'BOX_RECEIPT')
        stages['map'] = dict(ok=True, commit_revision=transition['map_revision'],
                             final_revision=final.map_revision, top_ratio=top['observed_ratio'])
        return dict(index=i, status='FULL_CYCLE_CONFIRMED', instance=summary['instance'],
                    request=plan.request_id, plan=plan.plan_digest, epoch=source['epoch'],
                    revision=plan.map_revision, prior_boxes=len(summary['placed']),
                    prior_cargo=summary['placed'], cargo_id=cargo.geometry.object_id,
                    cargo_digest=cargo_digest, cargo_phase=cargo.geometry.phase,
                    scene_sha256=summary['scene_sha256'],
                    cargo_scene_sha256=summary['cargo_scene_sha256'],
                    top_ratio=top['observed_ratio'], commit_revision=transition['map_revision'],
                    final_revision=final.map_revision,
                    certificate=dict(id=plan.certificate_id, files=files, samples=samples),
                    elapsed_s=response.elapsed_s, legs=[leg.name for leg in legs],
                    response_reason=response.reason, stages=stages)
    except _BoxFailure:
        raise
    except Blocked:
        raise
    except ValueError as reason:
        raise _BoxFailure(str(reason), stages)
    except (FileNotFoundError, KeyError, OSError) as missing:
        raise _BoxFailure('EVIDENCE_INTEGRITY:'+str(missing), stages)


def audit_refused(root, report, i, cycle, request_path, response_path):
    """Audit one prepare-refused cycle, migrated from handoff12.py."""
    driver = root/'driver'
    stages = {}
    summary = request = response = result = None
    epoch = None
    revision = None
    try:
        request = message(driver, report, 'prepare_request', PrepareJointOperationV2.Request, request_path)
        response = message(driver, report, 'prepare_response', PrepareJointOperationV2.Response, response_path)
        require(not response.success, 'REFUSED_CYCLE_REPORTS_READY:'+response.reason)
        folder = root/'runtime'/'prepare'/'cpp'/sha256(request.request_id.encode())
        if not folder.is_dir():
            raise Blocked(f'MISSING_ARCHIVE:{folder}')
        source = read_json(folder, 'identity.json')['source']
        epoch = source['epoch']
        revision = source['map_revision']
        summary, _ = box_inputs(folder)
        result = read_json(folder, 'result.json')
        require(not result.get('complete'), 'PREPARE_RESULT_MISMATCH')
        cycle_reason = cycle.get('reason') or ''
        require(result.get('reason') and result['reason'] in cycle_reason, 'CYCLE_REASON_MISMATCH')
        stages['draft'] = dict(ok=False, reason=result.get('reason') or 'UNKNOWN',
                               elapsed_s=result.get('elapsed_s'))
    except _BoxFailure:
        raise
    except Blocked:
        raise
    except ValueError as reason:
        raise _BoxFailure(str(reason), stages)
    except (FileNotFoundError, KeyError, OSError) as missing:
        raise _BoxFailure('EVIDENCE_INTEGRITY:'+str(missing), stages)
    for stage in STAGES:
        stages.setdefault(stage, dict(ok=False, reason='NOT_VERIFIED'))
    return dict(index=i, status='PREPARE_REFUSED', instance=summary['instance'],
                request=request.request_id, epoch=epoch, revision=revision,
                prior_boxes=len(summary['placed']), prior_cargo=summary['placed'],
                scene_sha256=summary['scene_sha256'], cargo_scene_sha256=summary['cargo_scene_sha256'],
                elapsed_s=stages['draft']['elapsed_s'], response_reason=response.reason,
                cycle_reason=cycle.get('reason'),
                blocked=dict(stage='draft', reason=stages['draft']['reason']),
                attempts=attempts_summary(result),
                stages=stages)


def chain_reasons(boxes):
    """Cross-box chaining: distinct instances, epoch, progress, prior cargo, scene."""
    reasons = []
    instances = [b['instance'] for b in boxes]
    if len(set(instances)) != len(instances):
        reasons.append('DUPLICATE_INSTANCE')
    for previous, box in zip(boxes, boxes[1:]):
        if box['epoch'] != previous['epoch']:
            reasons.append(f'EPOCH_CHANGED:box{box["index"]+1}')
        if previous.get('final_revision') is not None and box['revision'] < previous['final_revision']:
            reasons.append(f'STALE_MAP_PROGRESS:box{box["index"]+1}')
    for position, box in enumerate(boxes):
        expected = {b['cargo_id']: b['cargo_digest'] for b in boxes[:position]}
        if box['prior_cargo'] != expected:
            reasons.append(f'PRIOR_CARGO_MISMATCH:box{box["index"]+1}')
        if box['cargo_scene_sha256'] is not None and box['cargo_scene_sha256'] != box['scene_sha256']:
            reasons.append(f'SCENE_IDENTITY:box{box["index"]+1}')
    return reasons


def read_json_optional(root, name):
    path = root/name
    return json.loads(path.read_bytes()) if path.is_file() else None


def audit_case(case, expect_boxes):
    started = time.monotonic()
    root = Path(case)
    report_out = dict(case=str(root), expect_boxes=expect_boxes, boxes=[], reasons=[], blocked=[],
                      environment=None, outcome=None, cycles=None, completed=0)
    try:
        report = read_json(root/'driver', 'manifest.json')
        case_manifest = read_json(root, 'manifest.json')
        launch = read_json(root/'runtime', 'launch.json')
    except (Blocked, json.JSONDecodeError, KeyError) as item:
        report_out.update(verdict='BLOCKED', reasons=[f'{type(item).__name__}:{item}'],
                          audit_elapsed_s=time.monotonic() - started)
        return report_out
    receipt = read_json_optional(root, 'build_receipt.json')
    if receipt is not None:
        report_out['environment'] = dict(revision=receipt.get('revision'),
                                         dirty_paths=len(receipt.get('dirty') or []),
                                         passed=receipt.get('passed'))
    report_out['outcome'] = report.get('outcome')
    report_out['cycles'] = len(report['cycles'])
    config = launch.get('resolved', {})
    if not (str(config.get('operation_cpp_decision')).lower() == 'true' and
            config.get('occupancy_backend') == 'observer'):
        report_out['reasons'].append('PROFILE')
    cycles = report['cycles']
    # A failed action does not populate the cycle's final request_id.
    # The driver still records its Prepared transition and both action CDRs.
    prepared = [c for c in cycles if c.get('request_id') or any(
        event.get('event') == 'Prepared' for event in c.get('transitions', []))]
    try:
        def captures(pattern, count, code):
            paths = sorted((root/'driver').glob(pattern))
            if len(paths) != count:
                raise Blocked(f'{code}:found_{len(paths)}_expected_{count}')
            return paths
        requests = captures('*_prepare_request.cdr', len(cycles), 'PREPARE_REQUEST_COUNT')
        responses = captures('*_prepare_response.cdr', len(cycles), 'PREPARE_RESPONSE_COUNT')
        goals = captures('*_execute_goal.cdr', len(prepared), 'EXECUTE_GOAL_COUNT')
        results = captures('*_execute_result.cdr', len(prepared), 'EXECUTE_RESULT_COUNT')
        certificates = index_certificates(root/'runtime'/'prepare', len(prepared))
    except (Blocked, FileNotFoundError) as item:
        reason = str(item) if isinstance(item, Blocked) else f'MISSING_ARCHIVE:{item.filename}'
        report_out['blocked'].append(reason)
        report_out['verdict'] = 'BLOCKED'
        report_out['audit_elapsed_s'] = time.monotonic() - started
        return report_out
    except (ValueError, KeyError, TypeError, OSError, EOFError) as item:
        reason = str(item) if isinstance(item, ValueError) else 'EVIDENCE_INTEGRITY:'+str(item)
        report_out['reasons'].append(reason)
        report_out.update(verdict='FAILED', audit_elapsed_s=time.monotonic() - started)
        return report_out
    boxes = report_out['boxes']
    k = 0
    for i, cycle in enumerate(cycles):
        last_prepared = cycle is prepared[-1] if prepared else False
        try:
            if cycle in prepared:
                goal_path, result_path = goals[k], results[k]
                k += 1
                boxes.append(audit_prepared(root, report, i, cycle, requests[i], responses[i],
                                            goal_path, result_path, last_prepared, launch, certificates))
            else:
                boxes.append(audit_refused(root, report, i, cycle, requests[i], responses[i]))
        except _BoxFailure as failure:
            for stage in STAGES:
                failure.stages.setdefault(stage, dict(ok=False, reason='NOT_VERIFIED'))
            boxes.append(dict(index=i, status='FAILED', failure=failure.reason,
                              stages=failure.stages, request_id=cycle.get('request_id')))
            report_out['reasons'].append(f'box{i+1}:{failure.reason}')
        except Blocked as item:
            report_out['blocked'].append(f'box{i+1}:{item}')
    audited = [b for b in boxes if b.get('status') in AUDITED]
    report_out['completed'] = len([b for b in boxes if b.get('status') == 'FULL_CYCLE_CONFIRMED'])
    if len(audited) == len(cycles):
        report_out['reasons'].extend(chain_reasons(audited))
        if certificates:
            report_out['reasons'].append('UNBOUND_CERTIFICATE')
    if report.get('outcome') == 'TWO_BOX_PASS' and len(cycles) != 2:
        report_out['reasons'].append('OUTCOME_MISMATCH')
    stages_by_index = {s['stage']: s['outcome'] for s in report['stages']}
    if report_out['reasons']:
        verdict = 'FAILED'
    elif report_out['blocked']:
        verdict = 'BLOCKED'
    elif (len(cycles) == expect_boxes == 2 and report_out['completed'] == 2 and
          len({b['instance'] for b in audited}) == 2 and
          report.get('outcome') == 'TWO_BOX_PASS' and case_manifest.get('outcome') == 'TWO_BOX_PASS' and
          report.get('size_source') == 'measured' and case_manifest.get('capture_complete') and
          not case_manifest.get('residuals_after') and
          all(stages_by_index.get(f'box{i+1}_return_pick_ready') == 'pass' for i in range(2))):
        verdict = 'TWO_BOX_PASS'
    else:
        verdict = 'INCOMPLETE'
        if report_out['completed'] != expect_boxes:
            report_out['reasons'].append(f'EXPECTED_BOXES:completed_{report_out["completed"]}_of_{expect_boxes}')
    report_out['verdict'] = verdict
    report_out['audit_elapsed_s'] = time.monotonic() - started
    return report_out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', required=True, type=Path, help='captured simulation case directory')
    parser.add_argument('--expect-boxes', type=int, default=2, choices=[2],
                        help='boxes the case must close (V0 audits the two-box channel)')
    parser.add_argument('--output', required=True, type=Path, help='JSON audit report destination')
    args = parser.parse_args()
    report = audit_case(args.case, args.expect_boxes)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(f"{report['verdict']} completed={report['completed']}/{report['cycles']} "
          f"reasons={report['reasons']} blocked={report['blocked']}")
    if report['verdict'] == 'TWO_BOX_PASS':
        return 0
    return 2 if report['verdict'] == 'BLOCKED' else 1


if __name__ == '__main__':
    raise SystemExit(main())
