#!/usr/bin/env python3
"""Audit archived ULD survey, first Prepare map, and route without ROS calls."""
import argparse
from bisect import bisect_left
import hashlib
import json
from pathlib import Path
import sqlite3

import numpy as np

import lidar_evidence as evidence


ARM_TF_MAX_BRACKET_NS = 100_000_000
ARM_LINKS = tuple((('elfin_base' if index == 1 else f'elfin_link{index - 1}'),
                   f'elfin_link{index}') for index in range(1, 7))


def _json(path, inputs):
    return json.loads(inputs.read(path, 16 * 1024**2))


def _driver_rows(inputs):
    manifest = inputs.run / 'driver/manifest.json'
    if not manifest.is_file():
        return [], ['NO_DRIVER_MANIFEST']
    records = _json(manifest, inputs)['records']
    rows = []
    for record in records:
        file = record['file']
        if not file[:4].isdigit() or not file[4:5] == '_':
            continue
        rows.append(dict(record, boundary=file[5:].removesuffix('.cdr'),
                         file=str(inputs.path(file, inputs.run / 'driver')),
                         stored_sha256=record.get('stored_sha256', record['sha256'])))
    return rows, []


def _map_arrays(inputs, rows, config, output, label):
    """Return native receipts and exported states. native_maps checks every page."""
    from uld_occ_observer.srv import ReadCells

    missing = []
    receipts = evidence.native_maps(inputs, rows, config, missing, allow_priors=True)
    states, sources, page_count = bytearray(), bytearray(), 0
    completed = []
    files = []
    for row in rows:
        if row['boundary'] != 'observer_read_cells_response':
            continue
        page = evidence.boundary_message(inputs, row, ReadCells.Response)
        states.extend(page.states)
        sources.extend(page.evidence_sources)
        files.append(Path(row['file']).name)
        page_count += 1
        if not page.done:
            continue
        completed.append((bytes(states), bytes(sources), page_count, files))
        states, sources, page_count, files = bytearray(), bytearray(), 0, []
    if missing:
        return [], missing
    evidence.require(len(completed) == len(receipts), 'MAP_EXPORT_COUNT_MISMATCH')
    exported = []
    for index, (receipt, (raw, provenance, pages, page_files)) in enumerate(zip(receipts, completed)):
        evidence.require(hashlib.sha256(raw).hexdigest() == receipt['states_sha256'] and
                         hashlib.sha256(provenance).hexdigest() == receipt['evidence_sources_sha256'] and
                         pages == receipt['pages'], 'MAP_EXPORT_HASH_MISMATCH')
        nx, ny, nz = config.dimensions_xyz
        name = f'{label}_{index:02d}.npz'
        native = np.frombuffer(raw, dtype=np.uint8).reshape(nz, ny, nx)
        np.savez_compressed(output / name,
                            states=np.where(native == 3, 0, native).astype(np.uint8),
                            active=native != 3,
                            evidence_sources=np.frombuffer(provenance, dtype=np.uint8).reshape(nz, ny, nx))
        exported.append(dict(receipt, array=name,
                             array_sha256=hashlib.sha256((output / name).read_bytes()).hexdigest(),
                             page_files=page_files))
    return exported, []


def _arm_tf_samples(inputs):
    """Retain dynamic arm transforms and their per-link acquisition stamps."""
    from tf2_msgs.msg import TFMessage

    samples = {pair: {} for pair in ARM_LINKS}
    for path in sorted(inputs.run.glob('sensor_window/**/*.db3')):
        inputs.track(path)
        with sqlite3.connect(path.as_uri() + '?mode=ro&immutable=1', uri=True) as db:
            row = db.execute("SELECT id,type FROM topics WHERE name='/tf'").fetchone()
            if row is None:
                continue
            evidence.require(row[1] == 'tf2_msgs/msg/TFMessage', 'TF_TOPIC_TYPE_MISMATCH')
            for (raw,) in db.execute('SELECT data FROM messages WHERE topic_id=?', (row[0],)):
                for transform in evidence.decode(raw, TFMessage).transforms:
                    pair = (transform.header.frame_id, transform.child_frame_id)
                    if pair in samples:
                        stamp = transform.header.stamp.sec * 10**9 + transform.header.stamp.nanosec
                        samples[pair][stamp] = transform
    return samples


def _arm_tf_at(samples, stamp_ns):
    """Replay tf2 only when each arm link has adjacent, bounded samples."""
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException

    brackets = []
    replay = Buffer(cache_time=Duration(nanoseconds=ARM_TF_MAX_BRACKET_NS * 2))
    for pair in ARM_LINKS:
        stamps = sorted(samples[pair])
        index = bisect_left(stamps, stamp_ns)
        if index < len(stamps) and stamps[index] == stamp_ns:
            lower = upper = stamp_ns
        elif index > 0 and index < len(stamps):
            lower, upper = stamps[index - 1], stamps[index]
        else:
            return None
        if upper - lower > ARM_TF_MAX_BRACKET_NS:
            return None
        brackets.append(dict(parent=pair[0], child=pair[1], before_ns=lower,
                             after_ns=upper))
        replay.set_transform(samples[pair][lower], 'archived_arm_tf')
        if upper != lower:
            replay.set_transform(samples[pair][upper], 'archived_arm_tf')
    try:
        replay.lookup_transform('elfin_base', 'elfin_link6', Time(nanoseconds=stamp_ns))
    except TransformException:
        return None
    return brackets


def _view_integration(claim, previous, current, receipts):
    evidence.require(isinstance(claim, dict), 'SURVEY_VIEW_INTEGRATION_INCOMPLETE')
    required = ('arrival_stamp_ns', 'input_stamp_ns', 'sensor_id', 'observation_id',
                'observed_revision', 'map_revision', 'receipt_map_revision',
                'last_integrated_stamp_ns', 'config_digest', 'geometry_hash',
                'epoch', 'receipt_status')
    evidence.require(all(key in claim for key in required), 'SURVEY_VIEW_INTEGRATION_INCOMPLETE')
    identity = current['identity']
    matching = [receipt for receipt in receipts if receipt.status == 'INTEGRATED'
                and receipt.sensor_id == claim['sensor_id']
                and receipt.observation_id == claim['observation_id']
                and receipt.input_stamp_ns == claim['input_stamp_ns']]
    evidence.require(len(matching) == 1, 'SURVEY_VIEW_INTEGRATED_RECEIPT_MISSING')
    receipt = matching[0]
    actual = dict(arrival_stamp_ns=claim['arrival_stamp_ns'],
                  input_stamp_ns=receipt.input_stamp_ns, sensor_id=receipt.sensor_id,
                  observation_id=receipt.observation_id,
                  observed_revision=identity['observed_revision'],
                  map_revision=identity['map_revision'],
                  receipt_map_revision=receipt.identity.map_revision,
                  last_integrated_stamp_ns=identity['last_integrated_stamp_ns'],
                  config_digest=identity['config_digest'],
                  geometry_hash=identity['geometry_hash'], epoch=str(identity['epoch']),
                  receipt_status=receipt.status)
    evidence.require(all(claim[key] == actual[key] for key in required)
                     and type(claim['arrival_stamp_ns']) is int
                     and 0 < claim['arrival_stamp_ns'] < receipt.input_stamp_ns
                     and previous['identity']['last_integrated_stamp_ns'] < receipt.input_stamp_ns
                     <= identity['last_integrated_stamp_ns']
                     and identity['observed_revision'] > previous['identity']['observed_revision']
                     and identity['last_integrated_stamp_ns'] > previous['identity']['last_integrated_stamp_ns']
                     and receipt.identity.observed_revision == identity['observed_revision']
                     and receipt.identity.map_revision <= identity['map_revision']
                     and all(getattr(receipt.identity, key) == identity[key] for key in
                             ('epoch', 'geometry_hash', 'config_digest')),
                     'SURVEY_VIEW_INTEGRATION_MISMATCH')
    return actual


def _survey(inputs, driver, config, output):
    prepare_index = next((i for i, row in enumerate(driver)
                          if row['boundary'] == 'prepare_request'), len(driver))
    before = driver[:prepare_index]
    for index, row in enumerate(before):
        if row['boundary'] == 'entry_survey.json' and json.loads(
                evidence.boundary_bytes(inputs, row)).get('stage') == 'complete':
            before = before[:index + 1]
            break
    maps, missing = _map_arrays(inputs, before, config, output, 'survey')
    stages = []
    for row in before:
        if row['boundary'] != 'entry_survey.json':
            continue
        stage = json.loads(evidence.boundary_bytes(inputs, row))
        if stage.get('stage') not in ('initial', 'after_view', 'final', 'complete', 'view_result'):
            continue
        item = dict(stage=stage['stage'], file=Path(row['file']).name)
        if 'coverage' in stage:
            source = stage['coverage']['source']
            matches = [m for m in maps if int(m['page_files'][-1][:4]) < int(Path(row['file']).name[:4])
                       and all(str(m['identity'][key]) == str(source[key])
                       for key in ('epoch', 'map_revision', 'geometry_hash', 'config_digest'))]
            evidence.require(bool(matches), 'SURVEY_COVERAGE_MAP_MISMATCH')
            item.update(array=matches[-1]['array'], receipt=matches[-1],
                        unconfirmed_count=stage['coverage']['unconfirmed_count'])
        if stage['stage'] == 'view_result':
            item.update(view=stage.get('view'), result=stage.get('result'),
                        actual_newly_confirmed=stage.get('actual_newly_confirmed'),
                        integration=stage.get('integration'))
        if stage['stage'] == 'complete':
            item['survey_completed'] = stage.get('survey_completed')
        stages.append(item)
    views = []
    for index, stage in enumerate(stages):
        if stage['stage'] != 'view_result':
            continue
        evidence.require(index > 0 and stages[index - 1]['stage'] == 'after_view',
                         'SURVEY_VIEW_RESULT_WITHOUT_MAP')
        current = stages[index - 1]['receipt']
        previous = next((prior['receipt'] for prior in reversed(stages[:index - 1])
                         if 'receipt' in prior), None)
        evidence.require(previous is not None, 'SURVEY_VIEW_WITHOUT_PRIOR_MAP')
        with np.load(output / previous['array']) as before_map, np.load(output / current['array']) as after_map:
            gain = int(np.count_nonzero(before_map['active'] & (before_map['states'] == 0)
                                        & after_map['active'] & (after_map['states'] != 0)))
        evidence.require(gain == stage['actual_newly_confirmed'] and
                         current['identity']['observed_revision'] > previous['identity']['observed_revision'] and
                         current['identity']['map_revision'] >= previous['identity']['map_revision'],
                         'SURVEY_VIEW_GAIN_OR_REVISION_MISMATCH')
        views.append(dict(view=stage['view'], result=stage['result'], receipt=current,
                          newly_confirmed=gain, map_array=current['array'],
                          previous_receipt=previous, integration=stage['integration']))
    complete = any(stage['stage'] == 'complete' and stage.get('survey_completed') for stage in stages)
    if not complete:
        missing.append('SURVEY_NOT_COMPLETED')
    if not views:
        missing.append('NO_SURVEY_VIEWS')
    launch = _json(inputs.run / 'runtime/launch.json', inputs)
    direct = launch.get('observer_inputs', {}).get('lidar_frontend') == 'cpp_direct'
    end_stamp = maps[-1]['identity']['last_integrated_stamp_ns'] if maps else None
    clouds, receipts, bag_counts, bag_scope = evidence.scan_bags(
        inputs, None, end_stamp, missing, direct=direct)
    tf_samples = _arm_tf_samples(inputs)
    for view in views:
        current = view['receipt']
        previous = view.pop('previous_receipt')
        start = previous['identity']['last_integrated_stamp_ns']
        end = current['identity']['last_integrated_stamp_ns']
        selected = [r for r in receipts if start < r.input_stamp_ns <= end]
        join_missing = []
        claim = view.pop('integration')
        if claim is None:
            join_missing.append('NO_VIEW_INTEGRATION_CLAIM')
        else:
            view['integration'] = _view_integration(claim, previous, current, receipts)
        joined = evidence.join_acquisitions(clouds, selected, [current], join_missing, direct=direct)
        view.update(acquisition_scope_ns=[start, end], receipt_count=len(selected),
                    lidar_join=joined, reasons=join_missing)
        tf_matches = [dict(acquisition_stamp_ns=w['acquisition_stamp_ns'], brackets=brackets)
                      for w in joined['witnesses']
                      if (brackets := _arm_tf_at(tf_samples, w['acquisition_stamp_ns'])) is not None]
        view['arm_tf2'] = dict(matches=len(tf_matches), examples=tf_matches,
                               witness_examples=len(joined['witnesses']),
                               max_bracket_ns=ARM_TF_MAX_BRACKET_NS)
        if not tf_matches:
            join_missing.append('NO_BOUNDED_ARM_TF2_FOR_VIEW')
        missing.extend(join_missing)
    if len({view['view'] for view in views if view['newly_confirmed'] > 0 and
            view['lidar_join']['samples'] > 0}) < 2:
        missing.append('FEWER_THAN_TWO_INDEPENDENT_GAINING_VIEWS')
    status = 'PASS' if maps and stages and not missing else 'not_evaluated'
    return dict(status=status, reasons=list(dict.fromkeys(missing)),
                stages=stages, maps=maps, views=views,
                bag_counts=bag_counts, bag_scope=bag_scope,
                frontend_mode='cpp_direct' if direct else 'legacy_three_cloud')


def _prepare(inputs, driver, config, output):
    from luggage_msgs.srv import PrepareJointOperationV2
    from uld_occ_observer.srv import ReadCells

    rows = evidence.boundary_records(inputs, [])
    request_row = next((r for r in rows if r['boundary'] == 'prepare_request'), None)
    if request_row is None:
        return dict(status='not_evaluated', reasons=['NO_FIRST_PREPARE_REQUEST']), rows
    request_raw = evidence.boundary_bytes(inputs, request_row)
    request = evidence.decode(request_raw, PrepareJointOperationV2.Request)
    driver_request = next((r for r in driver if r['boundary'] == 'prepare_request'), None)
    if driver_request:
        driver_message = evidence.decode(evidence.boundary_bytes(inputs, driver_request),
                                         PrepareJointOperationV2.Request)
        evidence.require(str(driver_message) == str(request),
                         'DRIVER_PREPARE_REQUEST_MISMATCH')
    evidence.require(not request.slots, 'PREPARE_EXTERNAL_SLOTS')
    first = rows[rows.index(request_row):]
    next_request = next((i for i, r in enumerate(first[1:], 1)
                         if r['boundary'] == 'prepare_request'), len(first))
    first = first[:next_request]
    last_page = next((i for i, row in enumerate(first)
                      if row['boundary'] == 'observer_read_cells_response' and
                      evidence.boundary_message(inputs, row, ReadCells.Response).done), None)
    if last_page is None:
        return dict(status='not_evaluated', reasons=['NO_COMPLETE_FIRST_PREPARE_MAP'],
                    request_id=request.request_id), first
    maps, missing = _map_arrays(inputs, first[:last_page + 1], config, output, 'prepare')
    if missing or len(maps) != 1:
        return dict(status='not_evaluated', reasons=missing or ['NO_SINGLE_FIRST_PREPARE_MAP'],
                    request_id=request.request_id), first
    receipt = maps[0]
    identity = receipt['identity']
    evidence.require(request.expected_map_revision == identity['map_revision'] and
                     request.expected_map_epoch == str(identity['epoch']) and
                     request.geometry_hash == identity['geometry_hash'],
                     'FIRST_PREPARE_MAP_IDENTITY_MISMATCH')
    response_row = next((r for r in first if r['boundary'] == 'prepare_response'), None)
    response = (evidence.boundary_message(inputs, response_row, PrepareJointOperationV2.Response)
                if response_row else None)
    if response and response.success:
        plan = response.plan
        evidence.require(plan.request_id == request.request_id and
                         plan.map_revision == request.expected_map_revision and
                         plan.geometry_hash == request.geometry_hash,
                         'PREPARE_PLAN_IDENTITY_MISMATCH')
        plan_record = dict(certificate_id=plan.certificate_id, snapshot_id=plan.snapshot_id,
                           candidate_id=plan.candidate_id, legs=len(plan.legs))
    else:
        plan_record = None
    return dict(status='PASS' if response and response.success else 'not_evaluated',
                reasons=[] if response and response.success else
                        [response.reason if response else 'NO_PREPARE_RESPONSE'],
                request_id=request.request_id, slots=len(request.slots), map=receipt,
                response_success=response.success if response else None, plan=plan_record), first


def _scene(scene):
    ids = [obj.id for obj in scene.world.collision_objects]
    forbidden = [name for name in ids if name.startswith(('stack14_', 'Base_'))]
    evidence.require(not forbidden, 'SIM_FIXTURE_SCENE_OBJECTS: ' + ','.join(forbidden[:8]))
    return dict(objects=len(ids), occupancy_voxels=sum('occ-voxel-' in name for name in ids),
                fixture_ids=forbidden)


def _route(inputs, rows, prepare):
    from luggage_msgs.srv import ValidateRouteV2
    from moveit_msgs.msg import PlanningScene

    prefilter = []
    certificates = []
    pending = None
    for row in rows:
        kind = row['boundary']
        if kind == 'local_bound_prefilter_scene':
            prefilter.append(_scene(evidence.boundary_message(inputs, row, PlanningScene)))
        elif kind == 'certification_request':
            evidence.require(pending is None, 'UNPAIRED_CERTIFICATION_REQUEST')
            pending = row
        elif kind == 'certification_response':
            evidence.require(pending is not None, 'UNPAIRED_CERTIFICATION_RESPONSE')
            raw_req, raw_resp = evidence.boundary_bytes(inputs, pending), evidence.boundary_bytes(inputs, row)
            request = evidence.decode(raw_req, ValidateRouteV2.Request)
            response = evidence.decode(raw_resp, ValidateRouteV2.Response)
            evidence.require((request.request_id, request.route_digest, request.scene_digest) ==
                             (response.request_id, response.route_digest, response.scene_digest),
                             'CERTIFICATION_IDENTITY_MISMATCH')
            certificates.append(dict(request_id=request.request_id, certificate_id=hashlib.sha256(
                raw_req + raw_resp).hexdigest(), valid=response.all_valid and response.result == 0,
                result=response.result, detail=response.detail,
                loads=[_scene(scene) for scene in request.load_state_scenes]))
            pending = None
    issued_id = (prepare.get('plan') or {}).get('certificate_id')
    issued = [certificate for certificate in certificates if certificate['certificate_id'] == issued_id]
    if issued_id:
        evidence.require(len(issued) == 1 and issued[0]['valid'], 'ISSUED_CERTIFICATE_MISSING_OR_INVALID')
        evidence.require(len(issued[0]['loads']) == 3, 'ISSUED_LOAD_SCENES_INCOMPLETE')
    status = 'PASS' if issued_id and issued and prefilter else 'not_evaluated'
    return dict(status=status, reasons=[] if status == 'PASS' else ['NO_ISSUED_ROUTE_OR_PREFILTER'],
                prefilter=prefilter, issued=issued[0] if issued else None,
                certificates=certificates, unanswered=pending is not None)


def analyze(run, output):
    inputs = evidence.Inputs(run)
    result = dict(schema='uld-scan-audit-v1', run=str(inputs.run), verdict='not_evaluated', reasons=[])
    try:
        driver, missing = _driver_rows(inputs)
        config = evidence.map_configuration(inputs, missing)
        if config is None:
            result['reasons'] = missing
        else:
            result['survey'] = _survey(inputs, driver, config, output)
            result['prepare'], rows = _prepare(inputs, driver, config, output)
            result['route'] = _route(inputs, rows, result['prepare'])
            result['reasons'] = [reason for stage in ('survey', 'prepare', 'route')
                                 for reason in result[stage]['reasons']]
            result['verdict'] = 'PASS' if not result['reasons'] else 'not_evaluated'
    except (ValueError, KeyError, OSError, TypeError, RuntimeError) as error:
        result['verdict'] = 'FAIL'
        result['reasons'].append(str(error))
    try:
        result['inputs'] = inputs.finish()
    except evidence.EvidenceError as error:
        result['verdict'] = 'FAIL'
        result['reasons'].append(str(error))
        result['inputs'] = inputs.files
    result['judge_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', required=True, type=Path, help='Archived run directory')
    parser.add_argument('--output', required=True, type=Path, help='New report directory')
    args = parser.parse_args()
    run, output = args.run.resolve(), args.output.resolve()
    evidence.require(run.is_dir() and not output.exists() and not output.is_relative_to(run),
                     'RUN_REQUIRED_AND_OUTPUT_MUST_BE_FRESH_OUTSIDE_RUN')
    output.mkdir(parents=True)
    result = analyze(run, output)
    (output / 'report.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(json.dumps(dict(verdict=result['verdict'], reasons=result['reasons'], report=str(output / 'report.json'))))
    return 0 if result['verdict'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
