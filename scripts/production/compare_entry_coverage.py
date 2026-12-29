#!/usr/bin/env python3
"""Compare sealed empty-ULD surveys. Repeat --case PRESET WORLD SUMMARY.

PRESET is default, v2, surface or single_sweep. Use - for a pending M00
summary. An incomplete comparison emits diagnostics and exits 1.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np

from lidar_evidence import decode, require
from simulation_receipt import digest, verify_seal

PRESETS = ('default', 'v2', 'surface', 'single_sweep')


def read(path):
    return json.loads(path.read_bytes())


def one(items, name):
    matches = list(items)
    require(len(matches) == 1, f'EXPECTED_ONE_{name}: {len(matches)}')
    return matches[0]


def snapshot(folder, rows, config, scene, request_id):
    from chain_records import read_payload
    from chain_scene import observer_pages
    from uld_occ_observer.srv import GetSnapshot

    iterator = iter(rows)
    lease = next(row for row in iterator if row['boundary'] == 'observer_get_snapshot_response')
    response = decode(read_payload(folder, lease), GetSnapshot.Response)
    require(response.status == 'OK' and response.handle, 'INVALID_LEASE')

    def capture(name, kind):
        row = next(iterator)
        require(row['boundary'] == name, 'MISSING_' + name)
        return decode(read_payload(folder, row), kind)

    result = observer_pages(config, response, capture, scene, request_id)
    require(not result.source.verified_empty_sha256 and not result.source.initialization_id
            and not result.volume.cargo_geometry_json, 'EMPTY_OBSERVED_ONLY_REQUIRED')
    return result


def check_blockers(volume, blocked):
    nx, ny, nz = volume.dimensions_xyz
    require(volume.resolution_m == .02 and nz >= 79, 'GRID_MISMATCH')
    active = np.asarray(volume.active).reshape(nz, ny, nx)
    states = np.frombuffer(volume.states, dtype=np.uint8).reshape(active.shape)
    mask = np.zeros_like(active)
    for box in blocked:
        if box['state'] != 0:
            continue
        bounds = (np.array([box['lower'], box['upper']]) - volume.origin_container) / .02
        (x, y, z), (u, v, w) = np.rint(bounds).astype(int)
        require(np.allclose(bounds, np.rint(bounds), atol=1e-7, rtol=0)
                and 0 <= x < u <= nx and 0 <= y < v <= ny and 0 <= z < w <= nz,
                'BLOCKER_OFF_GRID')
        mask[z:w, y:v, x:u] = True
    unknown = active & (states == 0)
    require(not (unknown & ~mask).any(), 'UNKNOWN_UNBLOCKED')
    upper_band = slice(round(1.30/volume.resolution_m), round(1.58/volume.resolution_m))
    return int(unknown[upper_band].sum()) / int(active[upper_band].sum())


def first_prepare(folder, driver, config, launch, hello):
    from chain_records import iter_rows, read_payload
    from luggage_msgs.srv import PrepareJointOperationV2 as Prepare

    rows = iter_rows(folder/'prepare/boundaries.jsonl')
    first = next(row for row in rows if row['boundary'] == 'prepare_request')
    span = []
    for row in rows:
        require(row['boundary'] != 'prepare_request', 'FIRST_PREPARE_UNANSWERED')
        span.append(row)
        if row['boundary'] == 'prepare_response':
            break
    require(span and span[-1]['boundary'] == 'prepare_response', 'FIRST_PREPARE_UNANSWERED')
    req = decode(read_payload(folder/'prepare', first), Prepare.Request)
    reply = decode(read_payload(folder/'prepare', span[-1]), Prepare.Response)
    require(req == decode(read_payload(folder/'driver', driver), Prepare.Request)
            and req.request_id and not req.slots and reply.success
            and reply.plan.request_id == req.request_id, 'FIRST_PREPARE_MISMATCH')
    snap = snapshot(folder/'prepare', span, config, launch['scene_revision'], req.request_id)
    source = snap.source
    candidates = ((p, read(p)) for p in (folder/'prepare/cpp').glob('*/identity.json'))
    path, identity = one(((p, i) for p, i in candidates
                          if i['operation']['request_id'] == req.request_id), 'CPP_INPUT')
    data = read(path.with_name('input.json'))
    op, geometry = identity['operation'], data['geometry']
    require(identity['source'] == asdict(source) and data['request_id'] == req.request_id
            and source.map_revision == req.expected_map_revision == op['map_revision'] == reply.plan.map_revision
            and source.geometry_hash == req.geometry_hash == op['geometry_hash']
            and source.epoch == req.expected_map_epoch and source.content_sha256 == geometry['identity']
            and op['snapshot_id'] == reply.plan.snapshot_id and op['scene_revision'] == launch['scene_revision']
            and op['model_sha256'] == launch['model_sha256'] == req.expected_model_sha256
            and op['box_id'] == data['boxes'][0]['id'] == hello['arrival']['model_name']
            and not geometry['placed'], 'FIRST_MAP_IDENTITY_MISMATCH')
    require(snap.volume.origin_container[2] == .53 and req.robot_state_stamp_valid
            and source.last_integrated_stamp_ns <= req.robot_state_stamp_ns, 'INVALID_PREPARE_STAMP_OR_FLOOR')
    upper = check_blockers(snap.volume, geometry['blocked'])
    return dict(request_id=req.request_id, map_sha256=source.content_sha256, source=asdict(source),
                upper_unknown_fraction=upper, dimensions=data['boxes'][0]['dimensions_wdh'],
                transform=geometry['world_from_container'], snapshot_id=op['snapshot_id'])


def timings(stages, preset, count, prepare_time, returned_at):
    def intervals(name):
        for stage in stages:
            if stage['stage'] != name:
                continue
            start, elapsed = stage['begin'], stage['elapsed_s']
            require(stage['outcome'] == 'pass' and 0 < start < math.inf and 0 < elapsed < math.inf,
                    'INVALID_STAGE_' + name)
            yield start, start + elapsed

    default = preset == 'default'
    start = one(intervals('map_initialization' if default else 'entry_survey'), 'START')
    views = list(intervals('observe_uld_aperture_aim' if default else 'entry_survey_view'))
    back = one(intervals('return_pick_observe' if default else 'entry_survey_return_pick'), 'RETURN')
    finish = one(intervals('qualify_initial_observation'), 'QUALIFY')[1] if default else start[1]
    require(len(views) == count > 0 and start[0] <= views[0][0]
            and all(b <= c and b-a <= 120 for (a, b), (c, _) in zip(views, views[1:] + [back]))
            and back[0]-start[0] <= 480 and back[0] <= returned_at <= back[1]
            and back[1] <= finish <= prepare_time < math.inf
            and finish-start[0] <= 600, 'SURVEY_TIME_OR_RETURN_BUDGET')
    return dict(view_s=[end-begin for begin, end in views], return_s=back[1]-back[0],
                scan_s=finish-start[0], first_wait_s=prepare_time-start[0])


def survey_views(folder, rows, config, scene, settings):
    from chain_records import read_payload
    from luggage_mapping.entry_coverage import evaluate_entry_coverage
    from luggage_sim_runtime.entry_survey import EntryViewEvidence, require_fresh_view_evidence
    from uld_occ_observer.msg import UpdateReceipt

    views, receipts, maps = [], [], []
    previous = current = final = None
    for i, row in enumerate(rows):
        name = row['boundary']
        if name == 'entry_survey_integrated_receipt':
            receipts.append(decode(read_payload(folder, row), UpdateReceipt))
        if name != 'entry_survey.json':
            continue
        event = json.loads(read_payload(folder, row))
        stage = event['stage']
        if stage in ('initial', 'after_view', 'final'):
            begin = max(j for j in range(i) if rows[j]['boundary'] == 'observer_get_snapshot_response')
            snap = snapshot(folder, rows[begin:i], config, scene, 'entry-survey')
            coverage = evaluate_entry_coverage(snap).record()
            require(coverage == event['coverage'], 'COVERAGE_MISMATCH')
            maps.append(coverage)
            if stage == 'initial':
                previous = snap
            elif stage == 'after_view':
                current = snap
            else:
                final = snap
        elif stage == 'view_result':
            claim = event.get('integration')
            require(event['result'] == 'observed' and not event.get('prediction_only')
                    and current and claim and len(receipts) == 1, 'MISSING_VIEW_RECEIPT')
            receipt = receipts.pop()
            actual = require_fresh_view_evidence(previous, EntryViewEvidence(current, receipt),
                                                 claim['arrival_stamp_ns'], current.source.epoch)
            gain = (len(set(maps[-2]['unknown_keys']).difference(maps[-1]['unknown_keys']))
                    if previous else None)
            require(actual == claim and receipt.sensor_id == 'livox'
                    and receipt.observation_id == str(receipt.input_stamp_ns)
                    and 0 < receipt.accepted_points <= receipt.raw_points
                    and receipt.free_keys + receipt.hit_keys > 0
                    and event['actual_newly_confirmed'] == gain
                    and 0 < event['elapsed_s'] <= settings.view_budget_s, 'INVALID_VIEW_INTEGRATION')
            views.append(dict(view=event['view'], newly_confirmed=gain, accepted_points=receipt.accepted_points,
                              **actual))
            previous, current = current, None
        elif stage == 'complete':
            require(final and event['survey_completed'] is True and event['coverage'] == maps[-1]
                    and event['policy'] == settings.schema and not current and not receipts
                    and sorted(v['view'] for v in views) == event['tried'], 'INCOMPLETE_SURVEY')
            return views, asdict(final.source)
    raise ValueError('NO_SURVEY_COMPLETION')


def integration_stamp(record):
    return record.get('input_stamp_ns', record['last_integrated_stamp_ns'])


def check_views(views, frames, epoch, limit, final, source):
    require(0 < len(views) <= limit and len({v['view'] for v in views}) == len(views),
            'DUPLICATE_OR_EXCESS_VIEWS')
    last = revision = map_revision = 0
    seen = set()
    for i, record in enumerate([*views, final, source]):
        require(all(record[k] == source[k] for k in ('epoch', 'scene_revision', 'geometry_hash',
                                                     'config_digest', 'validity_generation'))
                and record['last_integrated_stamp_ns'] >= last and record['observed_revision'] >= revision
                and record['map_revision'] >= map_revision,
                'STALE_OR_MIXED_SNAPSHOT')
        if i < len(views):
            stamp = integration_stamp(record)
            require(last < record['arrival_stamp_ns'] < stamp <= record['last_integrated_stamp_ns']
                    and revision < record['observed_revision'] and record['view'], 'STALE_VIEW')
            matches = [f for f in frames if f['header_ns'] == stamp]
            if not matches:
                matches = [f for f in frames if f['stamp_min_ns'] <= stamp <= f['stamp_max_ns']]
            frame = one(matches, 'LIDAR_FRAME')
            require(frame['header_ns'] not in seen, 'REPEATED_SWEEP')
            seen.add(frame['header_ns'])
            require(frame['epoch'] == epoch and 0 < frame['n_hits'] <= frame['n_dense']
                    and re.fullmatch('[0-9a-f]{64}', frame['wire_sha256']), 'NO_VALID_ECHO')
            record.update(hits=frame['n_hits'], wire_sha256=frame['wire_sha256'])
        last, revision = record['last_integrated_stamp_ns'], record['observed_revision']
        map_revision = record['map_revision']


def inspect_world(world, preset):
    from chain_records import iter_rows, read_payload
    from luggage_mapping.observer import ObserverConfiguration
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    from moveit_msgs.action import ExecuteTrajectory

    manifest, acceptance = read(world/'manifest.json'), read(world/'acceptance.json')
    pin = acceptance['seal_sha256']
    require(pin and verify_seal(world, manifest, pin) == pin and acceptance['run_id'] == manifest['run_id']
            and acceptance['engine'] == manifest['engine'] == 'mujoco', 'INVALID_WORLD_SEAL')
    require(manifest['capture_complete'] is True and manifest['replay_possible'] is True, 'INCOMPLETE_WORLD')
    folder = world/'operation'
    launch, hello = read(folder/'launch.json'), read(world/'hello.json')
    owner = launch['map_owner']
    paths = []
    for key in ('geometry_file', 'config_file'):
        parts = Path(owner[key]).parts
        path = folder.joinpath(*parts[parts.index('map_owner'):]).resolve()
        require(path.is_relative_to(folder/'map_owner'), 'CONFIG_OUTSIDE_WORLD')
        paths.append(path)
    config = ObserverConfiguration.load(*paths)
    driver = read(folder/'driver/manifest.json')
    require(driver['capture_complete'] is True and driver['replay_possible'] is True, 'INCOMPLETE_DRIVER')
    rows = []
    for record in driver['records']:
        require(not rows or rows[-1]['wall_monotonic'] <= record['wall_monotonic'], 'DRIVER_CLOCK_ROLLBACK')
        name = re.fullmatch(r'\d+_(.+)\.cdr', Path(record['file']).name)[1]
        if name == 'prepare_request':
            break
        rows.append(dict(record, boundary=name))
    else:
        raise ValueError('NO_FIRST_PREPARE')
    first = first_prepare(folder, record, config, launch, hello)

    def payload(name):
        return read_payload(folder/'driver', one((r for r in rows if r['boundary'] == name), name))

    pickup = launch['resolved']['observe_pose_name']
    dispatch = 'observe_' + pickup + '_dispatch_result'
    returned_at = one((r['wall_monotonic'] for r in rows if r['boundary'] == dispatch), dispatch)
    returned = decode(payload(dispatch),
                      ExecuteTrajectory.Impl.GetResultService.Response)
    require(returned.status == 4 and returned.result.error_code.val == 1, 'RETURN_FAILED')
    scene = launch['scene_revision']
    survey_hash = manifest.get('survey_sha256')
    frozen = world/'input_entry_survey.json'
    command = manifest['driver']['command']
    require(command[command.index('--map-initialization')+1] == 'observed-only', 'INITIALIZATION_POLICY')
    if preset == 'default':
        require(not survey_hash and not frozen.exists() and '--entry-survey-config' not in command
                and not any(r['boundary'].startswith('entry_survey') for r in rows), 'NONDEFAULT_SURVEY')
        acquisition = json.loads(payload('startup_acquisition.json'))
        view, back = [json.loads(read_payload(folder/'driver', r)) for r in rows
                      if r['boundary'] == 'startup_observation.json']
        require(acquisition['views'] == [view] and acquisition['return_to_pickup'] == back
                and view['require_uld'] is True and back['view'] == pickup
                and view['arrival_stamp_ns'] < view['settled_stamp_ns'] <= view['last_integrated_stamp_ns']
                < back['arrival_stamp_ns'] < back['settled_stamp_ns'] <= first['source']['last_integrated_stamp_ns']
                and view['captures'][-1] == {k: view[k] for k in ('observed_revision', 'last_integrated_stamp_ns')},
                'INVALID_STARTUP_ACQUISITION')
        for claim, boundary in ((view, 'startup_observation.json'), (acquisition, 'startup_acquisition.json')):
            end = next(i for i, row in enumerate(rows) if row['boundary'] == boundary)
            begin = max(j for j in range(end) if rows[j]['boundary'] == 'observer_get_snapshot_response')
            snap = snapshot(folder/'driver', rows[begin:end], config, scene, 'startup')
            require(all(claim[k] == v for k, v in asdict(snap.source).items()), 'STARTUP_MAP_MISMATCH')
        views, final, limit = [view], acquisition, 1
    else:
        path = Path(__file__).parent/'config'/f'entry_survey_{preset}.json'
        settings = EntrySurveySettings.load(path)
        require(survey_hash == digest(path) == digest(frozen) and command.count('--entry-survey-config') == 1
                and Path(command[command.index('--entry-survey-config')+1]).name == frozen.name
                and EntrySurveySettings.from_record(json.loads(payload('entry_survey_config.json'))) == settings,
                'PRESET_HASH_MISMATCH')
        views, final = survey_views(folder/'driver', rows, config, scene, settings)
        limit = settings.max_views
    times = timings(driver['stages'], preset, len(views), record['wall_monotonic'], returned_at)
    frames = []
    for frame in iter_rows(world/'lidar_frames.jsonl'):
        if frame['kind'] == 'frame':
            if frame['t0_ns'] > first['source']['last_integrated_stamp_ns']:
                break
            frames.append(frame)
    check_views(views, frames, hello['epoch'], limit, final, first['source'])
    pair = dict(scene=scene, tf=digest(world/'transforms.yaml'), transform=first['transform'],
                sensors=manifest['sensors'], observer=launch['observer_inputs'], timing=manifest['ray_timing'],
                config=first['source']['config_digest'], geometry=first['source']['geometry_hash'],
                initial=hello['initial'], joints=frames[0]['motion']['q_start'], world=hello['world'],
                assets=hello['assets_sha256'], model=launch['model_sha256'], dimensions=first['dimensions'],
                generation=hello['arrival']['generation'], revision=manifest['revision'])
    require(first['source']['last_integrated_stamp_ns'] > final['last_integrated_stamp_ns']
            and first['source']['observed_revision'] > final['observed_revision'], 'NO_FRESH_PREPARE_MAP')
    return dict(run_id=manifest['run_id'], seal_sha256=pin, survey_sha256=survey_hash,
                pair=pair, views=views, **times, **first)


def metrics(case, summary):
    require(summary['request_id'] == case['request_id'] and summary['map_sha256'] == case['map_sha256'],
            'M00_IDENTITY_MISMATCH')
    layers, supported = summary['static_layers'], summary['supported_count']
    observed, upper = summary['observed_fraction'], summary['upper_unknown_fraction']
    require(isinstance(layers, list) and len(layers) == 4
            and all(type(n) is int and n >= 0 for n in [*layers, supported])
            and (observed is None or type(observed) in (int, float) and 0 <= observed <= 1)
            and type(upper) in (int, float) and math.isclose(upper, case['upper_unknown_fraction']),
            'INVALID_M00_METRICS')
    reference = summary['reference_sha256']
    sample = summary['union']['loaded']
    cells, count = sample['cells'], sample['observed']
    require(re.fullmatch('[0-9a-f]{64}', reference) and type(cells) is int and type(count) is int
            and 0 <= count <= cells and (observed == count/cells if cells else observed is None),
            'INVALID_SWEEP_REFERENCE')
    return dict(reference_sha256=reference, reference_cells=cells,
                static_layers=layers, static_count=sum(layers), fourth_layer=layers[3],
                supported_count=supported, observed_fraction=observed)


def select(cases):
    base = cases['default']
    require(all(c['pair'] == base['pair'] for c in cases.values()), 'UNPAIRED_SCENE_OR_INPUT')
    require(len({(c['reference_sha256'], c['reference_cells']) for c in cases.values()}) == 1,
            'UNPAIRED_SWEEP_REFERENCE')
    require(len({c['run_id'] for c in cases.values()}) == len(cases), 'REPEATED_RUN')
    choices = []
    for name, c in cases.items():
        c['first_wait_delta_s'] = c['first_wait_s'] - base['first_wait_s']
        delta = (c['supported_count'] - base['supported_count'], c['static_count'] - base['static_count'])
        if min(delta) >= 0 and max(delta) > 0:
            choices.append(name)
    require(all(c['observed_fraction'] is not None for c in cases.values()), 'MISSING_OBSERVED_FRACTION')
    if not choices:
        return 'default'
    return max(choices, key=lambda n: (cases[n]['supported_count'], cases[n]['static_count'],
                                       cases[n]['observed_fraction'], -cases[n]['scan_s']))


def compare(inputs):
    cases, issues = {}, {}
    for name, world, summary in inputs:
        if name not in PRESETS or name in cases:
            issues[name] = 'UNKNOWN_OR_DUPLICATE_PRESET'
            continue
        case = cases[name] = dict(world=str(world))
        try:
            case.update(inspect_world(Path(world).resolve(), name))
            require(summary != '-', 'MISSING_M00_SUMMARY')
            raw = Path(summary).read_bytes()
            case.update(metrics(case, json.loads(raw)), summary_sha256=hashlib.sha256(raw).hexdigest())
        except (ValueError, TypeError, KeyError, OSError, IndexError, RuntimeError,
                ImportError, AttributeError, ArithmeticError, StopIteration) as error:
            issues[name] = str(error) or type(error).__name__
    for name in PRESETS:
        if name not in cases:
            issues[name] = 'MISSING_WORLD'
    winner = None
    if not issues:
        try:
            winner = select(cases)
        except ValueError as error:
            issues['comparison'] = str(error)
    return dict(verdict='not_evaluated' if issues else 'PASS', issues=issues, selected=winner, cases=cases)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', nargs=3, action='append', required=True, metavar=('PRESET', 'WORLD', 'SUMMARY'))
    report = compare(parser.parse_args().case)
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(int(bool(report['issues'])))
