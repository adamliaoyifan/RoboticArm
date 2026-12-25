#!/usr/bin/env python3
"""Verify one closed simulation. Offline reads never modify the recorded world."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import multiprocessing
import json
import math
from pathlib import Path
import sys

from simulation_causes import check_teardown, failure_events
from runtime_metrics import StepStorage, tree_bytes
from simulation_receipt import RECEIPT, SEAL, atomic_json, digest, frozen_launch_profile, json_bytes, verify_seal
from simulation_verdict import CARGO_ENGINES, SATURATION_REASON, STEP_ENGINES, failure, mode_of, report


def read(path):
    return json.loads(path.read_bytes())


def require(condition, code):
    if not condition:
        raise ValueError(code)


def check_startup(root, manifest, newton, ready):
    from luggage_sim_runtime.controller_probe import read_probe_receipt

    runtime = root/'operation' if newton else root
    driver = runtime/('driver' if newton else 'readiness')
    launch = read((runtime if newton else root/'runtime')/'launch.json')
    if newton and ('config_digest' in launch or manifest.get('until_saturation')):
        frozen_launch_profile(root, launch, manifest['operation_config_sha256'])
    scope = launch['resolved']['operation_run_dir'] if newton else Path(
        launch['resolved']['operation_run_dir']).parent
    controllers = read_probe_receipt(runtime/'startup/controller_manager', run_scope=scope)
    require(controllers and controllers['ok'], 'CONTROLLER_RECEIPT')
    receipt = read(driver/'readiness.json')
    if manifest.get('engine') in CARGO_ENGINES:
        require(receipt['engine'] == manifest['engine'] and receipt['pickup_service_suffix'] == '_v2',
                'DRIVER_ENGINE_MISMATCH')
    require(receipt['controllers'] == controllers and receipt['clock_updates'] >= 2
            and len(set(receipt['joints'])) == 6 and receipt['scene_revision'] == launch['scene_revision']
            and receipt['model_sha256'] == launch['model_sha256']
            and receipt['map_backend'] == launch['map_owner']['backend'], 'GRAPH_READINESS')
    require(launch['operation_config_sha256'] == manifest['operation_config_sha256'], 'CONFIG_BINDING')
    if ready:
        facts = read(driver/'manifest.json')
        require(facts['outcome'] == 'READY_ONLY' and facts['capture_complete']
                and not facts['completed_boxes'] and not facts['cycles']
                and not list(driver.glob('*goal.cdr')), 'READY_MOTION')
        for item in facts['records']:
            name = item['file']
            require(Path(name).name == name and '_ready_' in name
                    and digest(driver/name) == item['sha256'], 'READY_RECORD')
        require(facts['records'], 'READY_RECORD')
        if newton:
            require((root/'vacuum.jsonl').stat().st_size == 0, 'READY_VACUUM')
    return str((driver/'readiness.json').relative_to(root))


def check_stream(root, mode, manifest, *, scans=None):
    hello = read(root/'hello.json')
    path = root/('camera.jsonl' if mode == 'camera' else 'lidar_frames.jsonl')
    if mode == 'lidar' and manifest.get('until_saturation') is True:
        from chain_execution import check_scans
        result = check_scans(root, manifest, hello['epoch'], scans=scans)
        return dict(evidence=[path.name], clock_domain='simulation', frames=result['frames'])
    frames = 0
    previous = -1
    with path.open() as stream:
        for row in map(json.loads, stream):
            if mode == 'lidar' and row['kind'] != 'frame':
                continue
            stamp = row['exposure_ns'] if mode == 'camera' else row['header_ns']
            require(row['epoch'] == hello['epoch'] and previous < stamp <= manifest['steps'] * hello['dt_ns'],
                    'SENSOR_EPOCH_OR_TIME')
            previous = stamp
            frames += 1
    require(frames > 0, 'SENSOR_STREAM_EMPTY')
    if mode == 'lidar':
        require(read(root/'lidar_summary.json')['frames'] == frames, 'LIDAR_FRAME_COUNT')
    return dict(evidence=[path.name], clock_domain='simulation', frames=frames)


def check_recording(root, manifest, mode):
    require(manifest.get('capture_complete') is True and not manifest.get('missing'),
            'RECORDING_INCOMPLETE')
    require(manifest.get('revision') and not manifest.get('dirty'), 'UNBOUND_REVISION')
    if manifest.get('engine') not in STEP_ENGINES:
        if manifest.get('run_id'):
            require(manifest.get('sensor_message_count', 0) > 0
                    and (root/'sensor_window/metadata.yaml').is_file(), 'SENSOR_BAG_MISSING')
        return
    require(manifest.get('exit_code') == 0 and manifest.get('steps', 0) > 0, 'BACKEND_INCOMPLETE')
    hello = read(root/'hello.json')
    require(hello['dt_ns'] == manifest['dt_ms'] * 1_000_000 and hello['bridge'] == manifest['pid']
            and hello['release'] == manifest['release'], 'NEWTON_SESSION')
    if mode == 'mujoco_saturation':
        from newton_clock import saturation_count, validate_failure_capture
        require(manifest['replay_possible'] is True and not manifest.get('first_failure')
                and manifest['outcome'] == 'SATURATION_CAPTURED' and hello['version']
                and manifest.get('reference') is None, 'SATURATION_CAPTURE')
        require(saturation_count(root, manifest) == manifest['loaded_boxes'], 'SATURATION_COUNT')
        steps = validate_failure_capture(root, manifest, manifest['step_limit'], pidfile=None)
        require(steps == manifest['steps'], 'STEP_COUNT')
        return
    boxes = 1
    if manifest.get('engine') in CARGO_ENGINES:
        boxes = manifest['box_count']
        box_ok = boxes >= 1 if manifest.get('engine') == 'mujoco' else 1 <= boxes <= 6
        require(type(boxes) is int and box_ok and hello.get('bodies', 1) == boxes
                and (boxes == 1 or mode in ('environment_execution','environment_pickup_truth')), 'ENVIRONMENT_BODIES')
        require(hello['solver'] == manifest['engine'] and hello['version']
                and manifest.get('reference') is None
                and manifest['size_source'] in ('measured','simulation_truth'), 'ENVIRONMENT_IDENTITY')
    if manifest.get('asset_schema'):
        from luggage_newton.assets import verify_recorded_release
        verify_recorded_release(manifest, hello)
        if manifest.get('sensors'):
            from luggage_description.operation_defaults import FrozenOperation
            FrozenOperation.restore(read(root/'operation_profile.json'), manifest['operation_config_sha256'])
    if mode not in ('production', 'declared_size'):
        from luggage_newton.step_trace import iter_steps
        count = 0
        initial = None
        active = 0
        for count, row in enumerate(iter_steps(root), 1):
            if boxes > 1:
                rows = row['bodies']
                generation = row['arrival']['generation']
                require(type(generation) is int and generation % 2 == 1
                        and 1 <= generation <= 2 * boxes - 1, 'ENVIRONMENT_GENERATION')
                index = generation // 2
                require(index in (active, active + 1) and (count > 1 or index == 0)
                        and row['arrival']['model_name'] == f"carryon_{hello['epoch']}_{generation}",
                        'ENVIRONMENT_ARRIVAL')
                require(len(rows) == boxes and all(
                    len(body) == 13 and all(math.isfinite(x) for x in body)
                    and abs(math.hypot(*body[3:7]) - 1) <= 1e-5 for body in rows)
                    and rows[index] == row['pose'] + row['twist'], 'ENVIRONMENT_STATE')
                active = index
            if mode == 'ready':
                if initial is None:
                    initial = row['q']
                require(row['q'] == initial and len(initial) == 6 and row['phase'] == 'PICKUP',
                        'READY_MOTION')
            require(row['epoch'] == hello['epoch'] and row['seq'] == count
                    and row['sim_ns'] == count * hello['dt_ns'], 'STEP_SEQUENCE')
        require(active == boxes - 1, 'ENVIRONMENT_SEQUENCE_INCOMPLETE')
        require(count == manifest['steps'], 'STEP_COUNT')


def check_decision(root, assets):
    from verify_live_decision import audit
    return audit(root, newton_eval_assets=assets)


def saturation_summary(manifest, boxes):
    from luggage_description.operation_ratios import replay_ratios

    ratios = replay_ratios(manifest)
    require(len(boxes) == manifest['loaded_boxes'] > 0, 'SATURATION_COUNT')
    gaps = [b[key] for b in boxes
            for key in ('minimum_held_clearance_m', 'session_minimum_motion_clearance_m')]
    collisions = sum(gap <= 0 for gap in gaps)
    drops = sum(b['settlement']['minimum_support_contacts'] < 1 for b in boxes)
    failed = sum(not (ratios.post_place_min_coverage_ratio <= b['decision']['post_place_top_ratio'] <= 1)
                 for b in boxes)
    require(all(map(math.isfinite, gaps)) and not collisions and not drops and not failed, 'SATURATION_GATES')
    return dict(loaded_boxes=len(boxes), refused_arrival=len(boxes)+1,
                reason=manifest['terminal_refusal']['detail'], minimum_clearance_m=min(gaps),
                motion_collisions=collisions, dropped_boxes=drops, coverage_failures=failed,
                capture_complete=manifest['capture_complete'], replay_possible=manifest['replay_possible'])


def check_cycle(root, manifest, mode, assets, checks):
    newton = manifest.get('engine') == 'newton'
    evaluation = mode == 'declared_size'
    require((newton and evaluation) == (assets is not None), 'EVALUATION_ASSET_SCOPE')
    if newton:
        from luggage_newton.step_trace import step_trace_files
        from newton_cycle_physics import check_physics
        with ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn')) as pool:
            physics = pool.submit(check_physics, root, manifest)
            checks['decision'] = check_decision(root, assets)
            facts = physics.result()
        checks['physics'] = dict(evidence=[*step_trace_files(root), 'contacts.bin', 'vacuum.jsonl'],
                                 clock_domain='simulation', facts=facts)
    else:
        checks['decision'] = check_decision(root, assets)
        if manifest.get('engine') not in STEP_ENGINES and 'physics_exit_code' in manifest:
            from historical_reference import audit_reference
            require(audit_reference(root, manifest['physics_exit_code'])['complete'],
                    'GAZEBO_REFERENCE_FAILED')
            checks['physics'] = dict(evidence=['reference_audit.json'], scope='reference_capture')
    stepped = manifest.get('engine') in STEP_ENGINES
    prefix = 'operation/' if stepped else ''
    for stage, path in [('perception', 'driver/manifest.json'), ('planning', 'prepare/boundaries.jsonl'),
                        ('execution', 'operation_state.json')]:
        if not stepped and stage != 'perception':
            path = 'runtime/' + path
        checks[stage] = dict(evidence=[prefix + path])
    if mode in ('environment_pickup_truth','newton_pickup_truth','mujoco_saturation'):
        checks['perception'] = dict(scope='lidar_occ_with_simulated_pickup_truth',
                                     evidence=['truth_pickup.jsonl','lidar_frames.jsonl'])
    if mode in ('declared_size', 'gazebo_declared_size'):
        checks['perception']['scope'] = 'acquisition_only'


def check_saturation_storage(root, manifest, row):
    receipt = root/RECEIPT
    existing = receipt.stat().st_size if receipt.is_file() else 0
    sealed = tree_bytes(root) - existing
    sizes = dict(manifest_bytes=(root/'manifest.json').stat().st_size, seal_bytes=(root/SEAL).stat().st_size,
                 acceptance_bytes=0, run_bytes=sealed)
    row['checks']['recording']['storage'] = sizes
    while (size := len(json_bytes(row))) != sizes['acceptance_bytes']:
        sizes.update(acceptance_bytes=size, run_bytes=sealed + size)
    StepStorage.check_receipt(manifest['storage'], closed=True, retained_bytes=sealed + max(existing, size))


def evaluate(root, manifest, expected=None, assets=None):
    checks = {}
    events = failure_events(root, manifest)
    pin = None
    mode = mode_of(manifest)
    saturated = mode == 'mujoco_saturation'
    cycle = saturated or mode in ('environment_pickup_truth','newton_pickup_truth','environment_execution',
                                 'production', 'declared_size', 'gazebo_execution', 'gazebo_declared_size')
    stepped = manifest.get('engine') in STEP_ENGINES
    stage = 'recording'
    try:
        pin = verify_seal(root, manifest, expected)
        if saturated and manifest.get('outcome') == 'SATURATION_CAPTURED':
            require(pin and manifest == read(root/'manifest.json') and len(events) == 1
                    and events[0]['code'] == 'NATIVE_REFUSAL' and events[0]['detail'] == SATURATION_REASON
                    and events[0]['counts'].get('completed_boxes') == manifest['loaded_boxes'],
                    'SATURATION_TERMINAL')
            events.clear()
        elif saturated and not events:
            raise ValueError('SATURATION_NOT_REACHED')
        check_teardown(manifest, events, checks)
        if not events:
            require(type(manifest.get('start_authorized')) is bool, 'AUTHORIZATION_MISSING')
            require(manifest.get('runner_exit_code', 0) == 0, 'RUNNER_INCOMPLETE')
            if pin and stepped and manifest.get('sensors') == 'both':
                driver = manifest['driver']
                require(driver['exit_code'] == int(saturated) and driver['wait_stop_reason'] == 'client_exit',
                        'DRIVER_INCOMPLETE')
            if stepped:
                if pin:
                    require(manifest.get('asset_schema') and manifest.get('newton_assets_sha256'),
                            'NEWTON_ASSET_IDENTITY')
                require(manifest.get('sensors') in (None, '', 'camera', 'lidar', 'both'), 'SENSOR_MODE')
                declared = manifest['loaded_boxes'] if saturated else manifest.get('box_count', 1)
                declared_ok = declared >= 1 if manifest.get('engine') == 'mujoco' else 1 <= declared <= 6
                require(type(declared) is int and declared_ok,
                        'NEWTON_OPERATION')
                if manifest['start_authorized']:
                    require(manifest.get('sensors') == 'both', 'NEWTON_OPERATION')
                else:
                    require(declared == 1, 'NEWTON_OPERATION')
            check_recording(root, manifest, mode)
            checks['recording'] = dict(evidence=['manifest.json'] + (['evidence.json'] if pin else []))
            stage = 'infrastructure'
            evidence = ['manifest.json']
            if mode == 'ready' or (pin and cycle):
                evidence.append(check_startup(root, manifest, stepped, mode == 'ready'))
            checks[stage] = dict(evidence=evidence)
            if mode == 'ready':
                checks[stage]['counts'] = dict(execute_goals=0, driver_motion_goals=0)
                if stepped:
                    checks[stage]['counts']['vacuum_requests'] = 0
            stage = 'audit'
            if cycle:
                check_cycle(root, manifest, mode, assets, checks)
                if mode in ('environment_pickup_truth', 'mujoco_saturation'):
                    from luggage_newton.step_trace import step_trace_files
                    from chain_execution import check_scans, checked_paths
                    from chain_timing import checked_boxes
                    stage = 'perception'
                    checks[stage]['lidar'] = check_scans(root, manifest, read(root/'hello.json')['epoch'])
                    stage = 'execution'
                    checks[stage]["uld"] = checked_paths(root, manifest, checks["decision"])
                    checks[stage]['evidence'].extend([*step_trace_files(root), 'vacuum.jsonl', 'hello.json'])
                    if saturated:
                        stage = 'physics'
                    boxes = checked_boxes(root, manifest, checks['decision'])
                    checks['execution']['boxes'] = boxes
                    if saturated:
                        checks['physics'] = dict(evidence=[*step_trace_files(root), 'vacuum.jsonl'],
                                                 clock_domain='simulation')
                        checks['saturation'] = saturation_summary(manifest, boxes)
                    stage = 'audit'
            elif mode in ('camera', 'lidar'):
                stage = 'perception'
                checks[stage] = check_stream(root, mode, manifest)
            elif mode == 'diagnostic':
                require(manifest.get('outcome') in (
                    'ENTITY_SESSION_COMPLETE', 'CLOCK_ONLY_COMPLETE', 'CYCLE_CAPTURED',
                    'ARM_SESSION_COMPLETE', 'ENTRY_SURVEY_COMPLETE', 'SAFE_SKIP_CONTROL_COMPLETE',
                    'BOX_SEQUENCE_PROCESSED_WITH_SKIPS', 'BOX_LIMIT_REACHED'), 'UNKNOWN_DIAGNOSTIC')
            checks['audit'] = dict(evidence=['manifest.json'], scope=mode)
            if saturated:
                stage = 'recording'
                row = report(manifest, pin, checks, events)
                try:
                    check_saturation_storage(root, manifest, row)
                except OSError as error:
                    raise ValueError(f'STORAGE_CHECK_FAILED:{error}') from error
                return row
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, IndexError, AssertionError) as error:
        if stage == 'audit' and 'decision' in checks:
            stage = 'physics'
        missing = isinstance(error, (FileNotFoundError, KeyError))
        code = 'EVIDENCE_INCOMPLETE' if missing else (str(error).split(':')[0] or 'AUDIT_FAILED')
        ref = {'NEWTON_FRAME': 'camera.jsonl', 'NEWTON_EXPOSURE': 'pickup',
               'CERTIFICATE_CAPTURE': 'operation/prepare/boundaries.jsonl',
               'NEWTON_SUPPORT': 'contacts.bin'}.get(code, 'manifest.json')
        if code == 'NEWTON_MISSING_EVIDENCE':
            ref = str(error).partition(':')[2].strip()
        if code == 'CERTIFICATE_CAPTURE' and not stepped:
            ref = 'runtime/prepare/boundaries.jsonl'
        if code == 'FINAL_MAP':
            ref = ('operation/' if stepped else '') + 'driver/manifest.json'
        if code == 'NEWTON_ACQUISITION':
            ref = next((str(p.relative_to(root)) for p in
                        (root/'operation/driver').glob('*_pickup_acquisition_receipt.cdr')), ref)
        if code == 'SEALED_EVIDENCE_CHANGED':
            ref = str(error).partition(':')[2]
        if isinstance(error, OSError) and error.filename:
            ref = str(Path(error.filename).relative_to(root)) if Path(error.filename).is_relative_to(root) else ref
        events.append(failure(stage, code, str(error), ref))
    return report(manifest, pin, checks, events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--output', type=Path, help='Write a copy outside the recorded world')
    parser.add_argument('--newton-eval-assets', type=Path)
    parser.add_argument('--seal-sha256', help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = args.root.resolve()
    if root.name == 'manifest.json' and root.is_file():
        root = root.parent
    output = args.output
    if output and output.resolve().is_relative_to(root):
        parser.error('Offline output must be outside the recorded world')
    manifest = {}
    try:
        manifest = read(root/'manifest.json')
        if not isinstance(manifest, dict):
            manifest = {}
            raise ValueError('INVALID_MANIFEST')
        row = evaluate(root, manifest, args.seal_sha256, args.newton_eval_assets)
    except Exception as error:
        row = report(manifest, None, {}, [failure('audit', 'AUDIT_FAILED', str(error))])
    if not manifest.get('run_id') and (root/'manifest.json').is_file():
        row['run_id'] = 'legacy-' + digest(root/'manifest.json')
    if args.seal_sha256 and row['seal_sha256'] != args.seal_sha256:
        parser.error('The judge result does not match the requested seal')
    if output:
        atomic_json(output, row)
    print(json.dumps(row, allow_nan=False, indent=2, sort_keys=True))
    return row['exit_code']


if __name__ == '__main__':
    sys.exit(main())
