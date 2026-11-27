#!/usr/bin/env python3
"""Recompute completed box1 from local snapshots; deserialize only, no ROS node/RPC."""
import argparse
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time
import traceback

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def load(filename, name):
    spec = importlib.util.spec_from_file_location(name, HERE/filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def normalize(plan):
    pose = plan.world_from_settled_box
    return dict(plan_digest=plan.plan_digest, candidate_id=plan.candidate_id,
        request_id=plan.request_id,
        world_from_settled_box=dict(translation=[getattr(pose.position,k) for k in 'xyz'],
            quaternion_xyzw=[getattr(pose.orientation,k) for k in 'xyzw']),
        measured_dimensions_wdh=list(plan.predicted_attachment.measured_dimensions_wdh),
        scene_revision=plan.scene_revision, snapshot_id=plan.snapshot_id,
        geometry_hash=plan.geometry_hash, model_sha256=plan.model_sha256,
        map_revision=plan.map_revision, observation_id=plan.observation_id)


def validate_binding(digest, prepared, goal, checks):
    if not checks or any(p['plan_digest'] != digest for p in [prepared,goal]+checks):
        raise ValueError('COMPLETED_PREPARE_EXECUTE_DIGEST_MISMATCH')
    # Runtime freshness checks may update observation/snapshot metadata. The issued
    # geometry and candidate identity must remain the same throughout this owner.
    fields = ('plan_digest','candidate_id','request_id','world_from_settled_box',
              'measured_dimensions_wdh')
    if any(any(p[k] != goal[k] for k in fields) for p in [prepared]+checks):
        raise ValueError('ISSUED_TARGET_CHANGED')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='result.json')
    parser.add_argument('--attempt', default='attempt_01.json')
    args = parser.parse_args()
    output, attempt = HERE/args.output, HERE/args.attempt
    if output.parent != HERE or attempt.parent != HERE or output.exists() or attempt.exists():
        raise ValueError('NEW_LOCAL_OUTPUTS_REQUIRED')
    begun = time.monotonic()
    attempt_record = dict(command=sys.argv, scope='offline archived box1 only',
        input_hashes={}, status='running')
    try:
        capture = json.loads((HERE/'capture.json').read_bytes())
        for row in capture['sources']:
            raw = (HERE/row['snapshot']).read_bytes()
            digest = sha(raw)
            attempt_record['input_hashes'][row['snapshot']] = digest
            if digest != row['sha256'] or len(raw) != row['bytes']:
                raise ValueError('CAPTURE_CHANGED:'+row['snapshot'])
        for name in ('capture.json','analyze_seed1_prefix.py'):
            attempt_record['input_hashes'][name] = sha((HERE/name).read_bytes())
        evidence = load('frozen_evidence.py','seed1_frozen_evidence')
        timing = load('captured_timing_helper.py','seed1_captured_timing')
        interval_controls = timing.self_check(evidence.interval_union)
        driver = json.loads((HERE/'driver_manifest.json').read_bytes())
        done = driver['completed_boxes'][0]
        assert len(driver['completed_boxes']) == 1 and done['success']
        assert done['plan_digest'] == capture['plan_digest']
        messages = {}
        for suffix in ('prepare_request','prepare_response','execute_goal','execute_result'):
            selected = [r for r in driver['records'] if r['file'].endswith('_'+suffix+'.cdr')]
            assert len(selected) == 1
            row = selected[0]
            messages[suffix] = (row, evidence.decode(evidence.raw_record(HERE/'driver',row),row['ros_type']))
        request_row, request = messages['prepare_request']
        response_row, response = messages['prepare_response']
        goal_row, goal = messages['execute_goal']
        result_row, execution_result = messages['execute_result']
        assert response.success and request.request_id == response.plan.request_id
        assert execution_result.status == 4 and execution_result.result.success
        assert execution_result.result.outcome == 'COMPLETE'
        assert execution_result.result.final_map_source.map_revision == done['map_revision']
        start, end = request_row['wall_monotonic'], response_row['wall_monotonic']
        trace = json.loads(response.trace_json)
        summary = timing.summarize(trace,start,end,response.plan.candidate_id,evidence.interval_union)
        summary['unknown'] = ['CPU versus blocking/wait decomposition inside measured stages',
                              'Physical capacity maximum and per-unit reliability',
                              'Post-settle physical mesh clearance']
        stage = next(r for r in driver['stages'] if r['stage']=='box1_prepare')
        assert stage['begin'] <= start <= end <= stage['begin']+stage['elapsed_s']
        summary.update(driver_prepare_stage=stage,
            driver_before_request_s=start-stage['begin'],
            driver_after_response_s=stage['begin']+stage['elapsed_s']-end,
            first_certified_since_driver_prepare_s=summary['incumbents'][0]['host_s']-stage['begin'],
            incumbent_initial_selections=1, incumbent_replacements=summary['incumbent_updates']-1)
        journal = [json.loads(line) for line in (HERE/'prepare_boundaries_prefix.jsonl').read_bytes().splitlines()]
        within = [r for r in journal if start <= r['monotonic_ns']/1e9 <= end]
        counts = Counter(r['boundary'] for r in within)
        summary['native_journal_counts'] = {kind:{direction:counts[kind+'_'+direction]
            for direction in ('request','response','terminal')} for kind in timing.NATIVE_TYPES}
        assert counts['local_request'] == summary['native_credit_check']['consumed']
        assert all(counts[k+'_request'] == counts[k+'_response'] for k in timing.NATIVE_TYPES)
        summary['native_service_request_total'] = sum(counts[k+'_request'] for k in timing.NATIVE_TYPES)
        prefilters = []
        for row in within:
            if row['boundary'] in ('local_candidate_prefilter','local_prefilter'):
                metadata = json.loads(evidence.raw_record(HERE/'prefilter',row))
                prefilters.append(dict(boundary=row['boundary'], source='prefilter/'+row['file'], **metadata))
        assert counts['local_candidate_prefilter'] == summary['prefilter']['attempts']
        summary['prefilter']['layers'] = {}
        for layer in ('local_candidate_prefilter','local_prefilter'):
            rows = [r for r in prefilters if r['boundary']==layer]
            summary['prefilter']['layers'][layer] = dict(records=len(rows),
                unique_request_ids=len({r['request_id'] for r in rows}),
                reasons=dict(Counter(r['reason'] for r in rows)),
                native_submitted=dict(Counter(str(r['native_submitted']) for r in rows)),
                collision_record_count=sum(bool(r['collisions']) for r in rows),
                deferred_objects_values=dict(Counter(str(r['deferred_objects']) for r in rows)),
                checked_boxes_values=dict(Counter(str(r['checked_boxes']) for r in rows)),
                duration_union_s=evidence.interval_union([(r['start_monotonic_ns']/1e9,
                    r['end_monotonic_ns']/1e9) for r in rows]))
        outer_ids = {r['request_id'] for r in prefilters if r['boundary']=='local_candidate_prefilter'}
        inner_ids = {r['request_id'] for r in prefilters if r['boundary']=='local_prefilter'}
        assert outer_ids == inner_ids
        summary['prefilter']['shared_request_ids'] = len(outer_ids)
        summary['prefilter']['metadata'] = prefilters
        execution_manifest = json.loads((HERE/'execution_manifest.json').read_bytes())
        assert execution_manifest['phase'] == 'COMPLETE'
        from luggage_msgs.srv import CheckPreparedOperationV2
        checks = [normalize(evidence.decode(evidence.raw_record(HERE/'execution',r),CheckPreparedOperationV2.Request).plan)
                  for r in execution_manifest['records']]
        prepared, issued = normalize(response.plan), normalize(goal.plan)
        validate_binding(done['plan_digest'], prepared, issued, checks)
        binding_controls = []
        for name, altered, check_rows in (
            ('missing execution owner check',issued,[]),
            ('wrong issued digest',dict(issued,plan_digest='invalid'),checks),
            ('wrong issued candidate',dict(issued,candidate_id='invalid'),checks)):
            try:
                validate_binding(done['plan_digest'],prepared,altered,check_rows)
            except ValueError:
                binding_controls.append(name)
            else:
                raise AssertionError('binding negative control passed:'+name)
        result = dict(schema='seed1-completed-box1-diagnostic-v1',
            product_revision=capture['product_revision'], dispatch_bundle=capture['dispatch_bundle'],
            scope='Exactly completed seed1 box1; no future payloads, sequence, rescore, native service or ROS node.',
            clocks='Measured elapsed durations are host monotonic seconds. Score planned_motion_ns is planned trajectory duration, not measured wall time. No ROS/simulation timestamps enter timing arithmetic.',
            completed=done, request=dict(request_id=request.request_id,budget_s=request.budget_s,
                host_s=start, response_host_s=end, response_reason=response.reason),
            preparation=summary, execution=dict(issued_target=issued, goal_source='driver/'+goal_row['file'],
                prepare_source='driver/'+response_row['file'], owner_check_count=len(checks),
                owner_phase=execution_manifest['phase'], result_status=execution_result.status,
                result_success=execution_result.result.success, outcome=execution_result.result.outcome,
                reason=execution_result.result.reason, goal_to_result_host_s=result_row['wall_monotonic']-goal_row['wall_monotonic'],
                driver_execute_stage=next(r for r in driver['stages'] if r['stage']=='box1_execute'),
                target_semantics='Execute-issued nominal settled-box pose in WORLD; dimensions are sizes. This is not an observed physical final pose.'),
            controls=dict(interval_accounting=interval_controls,binding_negative_controls=binding_controls,
                all_native_requests_have_responses=True, native_local_credit_equality=True),
            inputs=dict(attempt_record['input_hashes']),
            unsupported_claims=['causal speedup','prefilter efficacy improvement','reliability','physical maximum capacity'])
        save(output,result)
        attempt_record.update(status='pass', output=output.name,output_sha256=sha(output.read_bytes()))
        print(json.dumps(dict(first_certified_s=summary['first_certified_since_request_s'],
            improvement_s=summary['improvement_search_s'], prepare_s=stage['elapsed_s'],
            union=summary['windows'],certificate_count=summary['certified_records_count'],
            replacements=summary['incumbent_replacements'],prefilter=summary['prefilter']['layers'],
            native=summary['native_journal_counts']),indent=2))
    except Exception:
        attempt_record.update(status='failed', traceback=traceback.format_exc())
        raise
    finally:
        attempt_record['analysis_host_elapsed_s'] = time.monotonic()-begun
        save(attempt,attempt_record)


if __name__ == '__main__':
    main()
