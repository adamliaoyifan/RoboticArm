"""Report installed simulation timings from a sealed resource_probe run."""
import argparse
import json
from hashlib import sha256
from pathlib import Path

from luggage_newton.step_trace import iter_steps
from resource_probe import replay, stream
from simulation_receipt import valid_receipt, verify_seal


def read(path):
    return json.loads(path.read_bytes())


def only(rows, label):
    values = list(rows)
    if len(values) != 1:
        raise ValueError(f'{label} expected one record, got {len(values)}')
    return values[0]


def measure(cycle, frame, events, stages):
    identity = cycle['pickup_identity']
    arrival = dict(model_name=identity['model_name'], generation=identity['expected_generation'])
    matched = [e for e in events if e['switch']['arrival'] == arrival]
    if (frame['arrival'] != arrival or cycle['status'] != 'complete' or not cycle['placed']
            or [(e['before_mask'], e['switch']['operation'], e['mask']) for e in matched]
            != [('empty', 'attach', 'held'), ('held', 'release', 'empty')]):
        raise ValueError('incomplete or mismatched cycle')
    attach, release = matched
    if (attach['gate'] != 'ok' or not frame['seq'] < attach['seq'] < release['seq']
            or any(e['switch']['epoch'] != frame['epoch'] or e['switch']['seq'] != e['seq']
                   for e in matched)):
        raise ValueError('vacuum sequence')
    published = frame['published_ns'] / 1e9
    released = release['end_ns'] / 1e9
    prepared = only((s for s in stages if s['stage'] == cycle['prefix'] + 'prepare'
                     and s['outcome'] == 'pass'), 'prepare')
    if not (cycle['begin'] <= prepared['begin'] <= prepared['begin'] + prepared['elapsed_s']
            <= attach['start_ns'] / 1e9 and cycle['begin'] <= published <= attach['start_ns'] / 1e9
            <= attach['end_ns'] / 1e9 <= release['start_ns'] / 1e9 <= released <= cycle['end']
            and frame['exposure_ns'] < attach['switch']['sim_ns'] < release['switch']['sim_ns']):
        raise ValueError('cycle clock order')
    result = dict(index=cycle['index'], arrival=arrival, exposure_ns=frame['exposure_ns'],
                release_seq=release['seq'], prepare_wall_s=prepared['elapsed_s'],
                rgbd_publish_to_release_wall_s=released - published,
                exposure_to_release_sim_s=(release['switch']['sim_ns']-frame['exposure_ns']) / 1e9,
                cycle_wall_s=cycle['end'] - cycle['begin'])
    if 'domain' in frame:
        result['truth_state_to_release_wall_s'] = result.pop('rgbd_publish_to_release_wall_s')
        result['truth_state_to_release_sim_s'] = result.pop('exposure_to_release_sim_s')
        result['truth_stamp_ns'] = result.pop('exposure_ns')
        result['truth_state_to_cycle_end_wall_s'] = cycle['end'] - published
        result['size_wdh_m'] = frame['size']
    return result


def decision(world, cycle, frame, audit):
    """Trace the timestamp to the certified plan, retaining its container-frame target."""
    request = cycle['request_id']
    folder = world / 'operation/prepare/cpp' / sha256(request.encode()).hexdigest()
    identity = read(folder / 'identity.json')
    operation = identity['operation']
    search = read(folder / 'result.json')
    selected = search['selected']
    placement = selected['placement']
    if (not search['complete'] or request != audit['request'] or request != operation['request_id']
            or operation['observation_stamp_ns'] != frame['exposure_ns']
            or operation['generation'] != frame['arrival']['generation']
            or placement['box_id'] != frame['arrival']['model_name']
            or operation['map_revision'] != audit['revision']
            or cycle['plan_digest'] != audit['plan'] or not audit['certificate']
            or len(audit['legs']) != 6 or audit['certified_samples'] <= 0):
        raise ValueError('decision or certification mismatch')
    from chain_planes import CONTINUOUS, snapshot, support
    source = identity['source']
    inputs = read(folder/'input.json')
    geometry = inputs['geometry']
    if ('domain' in frame and frame['domain'] != operation['observation_id']
            or source['map_revision'] != operation['map_revision']):
        raise ValueError('map or truth binding')
    box = None
    if geometry.get('support_policy') == CONTINUOUS:
        boxes = inputs.get('boxes')
        if not isinstance(boxes, list) or not all(isinstance(b, dict) for b in boxes):
            raise ValueError('invalid decision boxes')
        box = only((b for b in boxes if b.get('id') == placement['box_id']), 'selected box')
        pinned = identity.get('support', {})
        if (inputs.get('request_id') != request or inputs.get('observation_identity') != operation['observation_id']
                or ('domain' in frame and operation.get('box_id') != box['id'])
                or not isinstance(pinned, dict)
                or json.dumps(box.get('bearing_direction'), sort_keys=True)
                != json.dumps(pinned.get('bearing_direction'), sort_keys=True)):
            raise ValueError('selected box binding')
    result = dict(occ=snapshot(world, source, geometry),
                planes=support(geometry, placement, source['content_sha256'], box),
                request=request, map_revision=operation['map_revision'],
                attempts=len(search['attempts']), attempt_reasons=[a['reason'] for a in search['attempts']],
                placed_ids=[obj['id'] for obj in geometry['placed']],
                support_ratio=placement['support_ratio'],
                world_from_pick_tool=selected["world_from_pick_tool"],
                world_from_release_tool=selected["world_from_release_tool"],
                target_container_m=placement['container_from_box']['translation'],
                yaw_deg=placement['directed_yaw_deg'],
                release_gap_m=selected['chosen_vertical']['release_gap_m'],
                plan=audit['plan'], certificate=audit['certificate'], legs=audit['legs'],
                certified_samples=audit['certified_samples'], post_place_top_ratio=audit['top_ratio'])
    if placement.get('support_policy') == CONTINUOUS:
        result['predicted_settlement_interval_m'] = placement['predicted_settlement_interval_m']
        result['layer_id'] = placement['layer_id']
    return result


def placement_error(motion, plan):
    from math import dist, isfinite
    xyz = motion['final_pose_container_xyz_xyzw'][:3]
    target = plan['target_container_m']
    lo, hi = plan.get('predicted_settlement_interval_m', (0., 0.))
    if not all(map(isfinite, [*xyz, *target, lo, hi])) or not 0 <= lo <= hi:
        raise ValueError('PLACEMENT_INTERVAL')
    drop = min(hi, max(lo, target[2] - xyz[2]))
    return dist(xyz, [target[0], target[1], target[2] - drop])


def checked_boxes(world, manifest, audit):
    from chain_execution import execution
    physical = execution(world, manifest)
    driver = read(world/'operation/driver/manifest.json')
    if manifest.get('until_saturation'):
        from verify_live_decision import completed_prefix as loaded_prefix
        driver = loaded_prefix(driver)
    boxes = audit.get('boxes', [dict(audit, index=1)])
    events = list(stream(world/'vacuum.jsonl'))
    frames = list(stream(world/'truth_pickup.jsonl'))
    by_seq = {f['seq']: f for f in frames}
    for step in iter_steps(world):
        if step['seq'] in by_seq:
            frame = by_seq[step['seq']]
            if step['phase'] != 'PICKUP' or any(step[k] != frame[k] for k in ('arrival','pose','sim_ns','epoch')):
                raise ValueError('truth sample mismatch')
            frame.update(exposure_ns=frame['sim_ns'], published_ns=step['received_ns'])
    result = []
    previous = set()
    for i, (cycle, box, motion, done) in enumerate(zip(
            driver['cycles'], boxes, physical, driver['completed_boxes'], strict=True), 1):
        request = cycle['request_id']
        meta = read(world/'operation/prepare/cpp'/sha256(request.encode()).hexdigest()/'identity.json')
        frame = only((f for f in frames if f['domain']==meta['operation']['observation_id']), 'truth')
        timing = measure(cycle, frame, events, driver['stages'])
        plan = decision(world, cycle, frame, box)
        if (not i == cycle['index'] == box['index'] == done['index']
                or done['plan_digest'] != plan['plan'] or not done['success']
                or frame['arrival']['generation'] != 2*i-1
                or set(plan['placed_ids']) != previous or plan['planes']['prior_boxes'] != i-1
                or (i > 1 and plan['occ']['integrated_ns'] <= events[2*i-3]['switch']['sim_ns'])):
            raise ValueError(f'PLACED_MAP_BINDING:{i}')
        error = placement_error(motion, plan)
        if error > .02:
            raise ValueError(f'PLACEMENT_ERROR:{i}')
        if manifest.get('until_saturation'):
            floor = motion['settlement']['minimum_floor_contacts']
            if (plan['layer_id'] == 0) != (floor > 0):
                raise ValueError(f'SUPPORT_LAYER:{i}')
        result.append(dict(timing, **motion, target_error_m=error, decision=plan))
        previous.add('joint-operation-placed:'+plan['plan'])
    return result


def completed_prefix(world, result):
    """Expose driver-confirmed prefix without conferring acceptance on failed runs."""
    path = world/'operation/driver/manifest.json'
    if path.exists():
        driver = read(path)
        for i, (cycle, done) in enumerate(zip(driver.get('cycles', []), driver.get('completed_boxes', [])), 1):
            if (cycle.get('status') != 'complete' or not done.get('success')
                    or not cycle.get('placed') or done.get('index') != i or cycle.get('index') != i
                    or not done.get('plan_digest') or cycle.get('plan_digest') != done['plan_digest']):
                break
            result['boxes'].append(dict(index=i, qualified=False, plan=done['plan_digest'],
                                        cycle_wall_s=cycle['end']-cycle['begin']))
    return result


def report(folder, *, recheck=False):
    world = folder / 'world'
    manifest = read(world / 'manifest.json')
    acceptance = read(world / 'acceptance.json')
    pin = verify_seal(world, manifest, acceptance['seal_sha256'])
    probe = replay(folder)
    process = probe['process']
    if (not pin or acceptance['revision'] != manifest['revision']
            or not valid_receipt(acceptance, manifest, pin, process['exit'])
            or acceptance['engine'] != manifest['engine']
            or not process['start'] <= manifest['launch_monotonic_s']
            <= manifest['finished_monotonic_s'] <= process['end']):
        raise ValueError('run identity or clock mismatch')
    result = dict(engine=manifest['engine'], revision=manifest['revision'],
                  seal_sha256=pin, run_id=manifest['run_id'], dt_ms=manifest['dt_ms'],
                  mode=acceptance['mode'], verdict=acceptance['verdict'],
                  first_failure=acceptance['first_failure'], process_wall_s=process['seconds'],
                  capture_ok=probe['capture_ok'], resources=probe['totals'],
                  sensors=probe['world']['sensors'], boxes=[])
    if recheck:
        # Keep the original exit, verdict and failure even when the current
        # independent judge can recover complete measurements.
        from accept_simulation import evaluate
        acceptance = evaluate(world, manifest, expected=pin)
        result['recheck'] = dict(verdict=acceptance['verdict'], first_failure=acceptance['first_failure'])
    if acceptance['exit_code'] or process['exit']:
        return completed_prefix(world, result)
    if acceptance['mode'] in ('environment_pickup_truth', 'mujoco_saturation'):
        from chain_execution import check_scans
        result['lidar'] = check_scans(world, manifest, read(world/'hello.json')['epoch'])
        result['boxes'] = checked_boxes(world, manifest, acceptance['checks']['decision'])
        if result['boxes'] != acceptance['checks']['execution']['boxes']:
            raise ValueError('execution audit mismatch')
        return result
    truth = acceptance['mode'] in ('newton_pickup_truth', 'environment_pickup_truth')
    if not truth and acceptance['mode'] not in ('production', 'environment_execution'):
        raise ValueError('requires a measured stepped execution')
    audit = acceptance['checks']['decision']
    boxes = audit.get('boxes', [dict(audit, index=1)])
    driver = world / 'operation/driver'
    log = read(driver / 'manifest.json')
    if (not manifest['box_count'] or len(boxes) != manifest['box_count']
            or len(log['cycles']) != manifest['box_count']
            or len(log['completed_boxes']) != manifest['box_count']):
        raise ValueError('incomplete driver')
    pickups = [read(p) for p in (world / 'pickup').glob('*/manifest.json')]
    receipts = [read(p) for p in driver.glob('*_pickup_acquisition_receipt.cdr')]
    if truth:
        frames = list(stream(world/'truth_pickup.jsonl'))
        samples = {f['seq']:f for f in frames}
        final = None
        for step in iter_steps(world):
            final = step
            if step['seq'] in samples:
                f = samples[step['seq']]
                if any(step[k] != f[k] for k in ('arrival','pose','sim_ns','epoch')):
                    raise ValueError('truth sample mismatch')
                f.update(exposure_ns=f['sim_ns'], published_ns=step['received_ns'])
        if final is None or final['seq'] != manifest['steps']:
            raise ValueError('missing final state')
        states = final['bodies'] if len(boxes) > 1 else [final['pose']]
        if len(states) != len(boxes):
            raise ValueError('missing final cargo pose')
    else:
        frames = list(stream(world / 'camera.jsonl'))
    result['lidar_profiles'] = sorted({r.get('ray_timing','midpoint')+'/'+r.get('geometry_precision','default')
        for r in stream(world/'lidar_frames.jsonl') if r['kind']=='frame'})
    events = list(stream(world / 'vacuum.jsonl'))
    for i, cycle in enumerate(log['cycles'], 1):
        identity = cycle['pickup_identity']
        if truth:
            request = cycle['request_id']
            meta = read(world/'operation/prepare/cpp'/sha256(request.encode()).hexdigest()/'identity.json')
            frame = only((f for f in frames if f['domain']==meta['operation']['observation_id']), 'truth')
        else:
            pickup = only((p for p in pickups if p['success'] and p['instance_id'] == identity['model_name']
                           and p['generation'] == identity['expected_generation']), 'pickup')
            stamp = pickup['rgb_stamp_ns']
            receipt = only((r for r in receipts if r['acquisition_stamp_ns'] == stamp), 'acquisition')
            if (cycle['index'] != i or not receipt['selected_acquisition_complete']
                    or stamp != pickup['depth_stamp_ns'] or not pickup['source_lower_bound_ns'] < stamp):
                raise ValueError('unbound acquisition')
            frame = only((f for f in frames if f['exposure_ns'] == stamp), 'camera')
        box = only((b for b in boxes if b['index'] == i), 'decision')
        timing = measure(cycle, frame, events, log['stages'])
        if truth:
            if cycle['index'] != i or frame['arrival']['generation'] != 2*i-1:
                raise ValueError('arrival order mismatch')
            timing['final_pose_container_xyz_xyzw'] = states[i-1][:7]
        result['boxes'].append(dict(timing, decision=decision(world, cycle, frame, box)))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='resource_probe directory containing world/')
    parser.add_argument('--recheck', action='store_true', help='Repeat the judge without changing archived results')
    args = parser.parse_args()
    output = report(args.folder, recheck=args.recheck)
    print(json.dumps(output, indent=2, allow_nan=False))
    raise SystemExit(int(output['verdict'] != 'PASS' or not output['capture_ok']))
