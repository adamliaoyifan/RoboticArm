"""Read-only Wave A evidence extraction and finite-cohort acceptance arithmetic."""
import argparse
from collections import Counter
import gzip
import hashlib
import itertools
import json
import math
from pathlib import Path
import statistics

from planning_step0_breakdown import analyze, exclusive
from planning_runtime_health import inspect_runtime
from connection_replay_inputs import boundary_bytes


def audit_unit(folder):
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import PrepareJointOperationV2, ValidateRouteV2
    from luggage_description.frame_transforms import rotate_vector
    m = json.loads((folder/'manifest.json').read_text())
    if not m.get('capture_complete') or not m.get('success'):
        return dict(status='not_evaluated', folder=str(folder), manifest=m,
                    runtime_health=inspect_runtime(folder))
    response = deserialize_message(gzip.decompress((folder/'prepare_response.cdr.gz').read_bytes()), PrepareJointOperationV2.Response)
    trace = json.loads(response.trace_json)
    analysis = analyze(folder)
    selected = m['decision_metrics']['selected']
    incumbents = [r for r in trace if r[0] == 'incumbent']
    origin = incumbents[0][3] - m['first_certificate_s']
    winning = next(r[3] for r in incumbents if r[2] == selected['layout_comparison_key'])
    finish = next(r[1] for r in trace if r[0] == 'search_finished')
    scores = {r[2]: r[3]['values'] for r in trace if r[0] == 'placement_policy_score'}
    intervals = [r for r in trace if r[0] == 'timing_interval']
    cert_intervals = [r for r in intervals if r[1:3] == ['batched_search', 'certification']]
    errors, certificates, calls = [], {}, []
    counts = Counter()
    activation = None
    request = None
    for row in map(json.loads, (folder/'prepare/boundaries.jsonl').read_text().splitlines()):
        raw = boundary_bytes(folder/'prepare', row)
        stored = (folder/'prepare'/row['file']).read_bytes()
        if hashlib.sha256(raw).hexdigest() != row['sha256'] or hashlib.sha256(stored).hexdigest() != row['stored_sha256']:
            errors.append(row['file'])
        counts[row['boundary']] += 1
        if row['boundary'] == 'atlas_activation':
            activation = json.loads(raw)
        if row['boundary'] == 'certification_request':
            request = raw
            stamp = row['monotonic_ns']/1e9
            matching = [r for r in cert_intervals if r[3] <= stamp <= r[4]]
            if len(matching) != 1:
                raise ValueError('CERTIFICATION_STAGE_JOIN_NOT_UNIQUE')
            stage = matching[0]
            calls.append(dict(candidate=stage[6], score=scores[stage[6]], start_s=stage[3]-origin,
                post_winning_tie=stage[3] > winning and scores[stage[6]] == selected['layout_comparison_key']))
        if row['boundary'] == 'certification_response':
            reply = deserialize_message(raw, ValidateRouteV2.Response)
            certificates[hashlib.sha256(request+raw).hexdigest()] = bool(reply.all_valid and len(reply.leg_results) == 6 and all(leg.valid for leg in reply.leg_results))
    for name, meta in m['payload_inventory'].items():
        stored = (folder/name).read_bytes()
        if hashlib.sha256(gzip.decompress(stored)).hexdigest() != meta['sha256'] or hashlib.sha256(stored).hexdigest() != meta['stored_sha256']:
            errors.append(name)
    rpc_pairs_complete = all(count == counts[name[:-8]+'_response']
                             for name, count in counts.items() if name.endswith('_request'))
    replay_possible = bool(m['capture_complete'] and not errors and rpc_pairs_complete
        and 'prepare_request.cdr.gz' in m['payload_inventory']
        and 'prepare_response.cdr.gz' in m['payload_inventory'])
    # Report both the inclusive post-winning search tail and a disjoint stage
    # partition. Never sum nested producer, admission and contact intervals.
    clipped = [(max(winning, r[3]), min(finish, r[4]), r[1]+':'+r[2])
               for r in intervals if r[4] > winning and r[3] < finish]
    tail_stages = exclusive(clipped)
    memory = [json.loads(line) for line in (folder/'memory.jsonl').read_text().splitlines()]
    health = inspect_runtime(folder)
    collection = [json.loads(p.read_text()) for p in (folder/'collection').glob('*/health.json')]
    centre, quaternion = selected['world_translation'], selected['world_quaternion_xyzw']
    dimensions = list(map(float, response.plan.predicted_attachment.measured_dimensions_wdh))
    corners = [[a+b for a, b in zip(centre, rotate_vector(quaternion, tuple(s*d/2 for s, d in zip(signs, dimensions))))]
               for signs in itertools.product((-1, 1), repeat=3)]
    return dict(status='complete', folder=str(folder), revision=m['revision'], success=m['success'], reason=m['reason'],
        capture_complete=m['capture_complete'], replay_possible=replay_possible,
        raw_sha_errors=errors, selected_raw_certificate_valid=certificates.get(response.plan.certificate_id, False),
        native_sha256=[p['executable_sha256'] for p in m['processes']], stopped=all(p['stopped'] for p in m['processes']),
        activation=activation, runtime_health=health, collection_health=collection,
        input_sha256=m['input_manifest_sha256'], profile=m['search_profile'], configuration=m['configuration'],
        wall_s=analysis['wall_s'], closure_error_s=analysis['closure_error_s'],
        rss_mib=max(sum(p['VmRSS'] for p in [row['host']]+row['native']) for row in memory)/2**20,
        nominal_duration_s=m['plan_metrics']['nominal_sequential_leg_duration_s'],
        leg_metrics=m['plan_metrics']['legs'], first_certificate_s=m['first_certificate_s'],
        winning_layout_s=winning-origin, post_winning_search_tail_s=finish-winning,
        post_winning_total_remaining_s=analysis['wall_s']-(winning-origin),
        post_search_response_s=analysis['wall_s']-(finish-origin),
        post_winning_exclusive_stages_s=tail_stages,
        post_winning_uninstrumented_s=finish-winning-math.fsum(tail_stages.values()),
        native_call_counts=dict(counts), certification_calls=calls,
        post_winning_tie_certifications=sum(r['post_winning_tie'] for r in calls),
        selected=selected, dimensions_wdh=dimensions, occupied_world_corners=corners,
        schedule=analysis['schedule'], native_stage_exclusive_s=analysis['native_stage_exclusive_s'],
        tie_pruned_events=sum(r[0] == 'position_layout_tie_pruned' for r in trace))


def judge(units):
    expected = {f'seed{s}_{v}' for s in range(3) for v in ('B0', 'WA')} | {'seed1_WA_off'}
    if set(units) != expected or any(u.get('status', 'complete') != 'complete' for u in units.values()):
        return dict(verdict='NOT_EVALUATED', errors=['SEVEN_COMPLETE_UNITS_REQUIRED'])
    errors, pairs, flags = [], [], []
    def check(name, condition):
        if not condition:
            errors.append(name)
    baseline = units['seed0_B0']
    for name, u in units.items():
        check('CAPTURE_OR_RUNTIME', u['success'] and u['capture_complete'] and u['replay_possible'] and u['stopped'] and not u['raw_sha_errors'] and u['runtime_health']['verdict'] == 'PASS')
        check('RAW_SIX_LEG_CERTIFICATE', u['selected_raw_certificate_valid'])
        check('NATIVE_IDENTITY', u['native_sha256'] == baseline['native_sha256'])
        check('ATLAS_DISABLED', u['activation']['active'] is False)
        check('TIME_CLOSURE', math.isfinite(u['closure_error_s']) and abs(u['closure_error_s']) <= 1e-6)
        check('FINITE_COST', all(math.isfinite(u[k]) and u[k] > 0 for k in ('wall_s', 'rss_mib', 'nominal_duration_s')))
        check('INPUT', u['input_sha256'] == '41ef98f7430e0035ce23edb7508292504aa5a3c241f0026091ea003b24f9f248')
        profile = {k:v for k,v in u['profile'].items() if k != 'prune_certified_layout_ties'}
        reference = {k:v for k,v in baseline['profile'].items() if k != 'prune_certified_layout_ties'}
        check('PROFILE', profile == reference)
        check('FLAG', u['profile'].get('prune_certified_layout_ties', False) == name.endswith('_WA'))
        # Optional collection tracing may be disabled symmetrically. The raw
        # RPC archive and ordinary structured search trace remain mandatory.
        check('TRACE_MODE', bool(u['collection_health']) == bool(baseline['collection_health']))
        check('TRACE_OVERHEAD', all(h['complete'] and h['emit_fraction'] <= .02 for h in u['collection_health']))
    for seed in range(3):
        a, b = (units[f'seed{seed}_{v}'] for v in ('B0', 'WA'))
        check('LAYOUT', len(b['selected']['layout_comparison_key']) == 8 and tuple(b['selected']['layout_comparison_key']) <= tuple(a['selected']['layout_comparison_key']))
        ties = a['post_winning_tie_certifications']
        check('TIE_SAMPLE', ties > 0)
        reduction = 1-b['post_winning_tie_certifications']/ties if ties else None
        check('TIE_REDUCTION', reduction is not None and reduction >= .9)
        wall = 1-b['wall_s']/a['wall_s']
        check('WALL_EACH', wall >= .35)
        ratio = b['nominal_duration_s']/a['nominal_duration_s']
        if ratio > 1.15:
            flags.append(dict(seed=seed, duration_ratio=ratio, review='NOMINAL_DURATION_OVER_115_PERCENT'))
        pairs.append(dict(seed=seed, wall_reduction=wall, tie_reduction=reduction, duration_ratio=ratio))
    median = statistics.median(p['wall_reduction'] for p in pairs)
    check('WALL_MEDIAN', median >= .5)
    check('RSS_BOUND', max(units[f'seed{s}_WA']['rss_mib'] for s in range(3)) <= max(units[f'seed{s}_B0']['rss_mib'] for s in range(3))+32)
    off, on = units['seed1_WA_off'], units['seed1_WA']
    return dict(verdict='FAIL' if errors else 'PASS', errors=sorted(set(errors)), pairs=pairs,
        median_wall_reduction=median, duration_review_flags=flags,
        single_factor=dict(wall_reduction=1-on['wall_s']/off['wall_s'],
            off_ties=off['post_winning_tie_certifications'], on_ties=on['post_winning_tie_certifications']),
        scope='finite archived three-seed paired cohort; no fleet reliability or execution authorization')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--unit', type=Path)
    group.add_argument('--campaign', type=Path)
    group.add_argument('--input', type=Path, help='Extracted units for gate-control arithmetic')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.unit:
        result = audit_unit(args.unit)
    else:
        units = json.loads(args.input.read_text()) if args.input else {
            name: audit_unit(args.campaign/name) for name in
            [f'seed{s}_{v}' for s in range(3) for v in ('B0', 'WA')]+['seed1_WA_off']
            if (args.campaign/name/'manifest.json').is_file()}
        result = dict(units=units, **judge(units))
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k in ('verdict', 'errors', 'wall_s', 'post_winning_search_tail_s', 'post_winning_tie_certifications', 'median_wall_reduction')}))
    return int(result.get('verdict', 'PASS') != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())
