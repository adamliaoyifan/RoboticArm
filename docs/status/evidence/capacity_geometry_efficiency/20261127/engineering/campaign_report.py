"""Offline finite-prefix comparison; executed issued targets, never admission hints.

Run in the frozen workspace's run.sh environment. G7 geometry helpers are read
only; the production evidence helper verifies CDR hashes and unions intervals.
This tool records measurements, not a new product verdict or physical capacity.
"""
import argparse
from collections import Counter
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path
import sys


REPOSITORY = Path(__file__).resolve().parents[6]
G7 = REPOSITORY/'docs/status/evidence/compact_capacity_exploration/20261126'
LAYOUT_HELPERS = (G7/'comparison/layout_report.py', G7/'comparison/layout_metrics.py')
BASELINE_COUNTS = dict(coverage1=1, original3=3, seed0=3, seed1=0, seed2=3)
TARGET_COUNTS = dict(coverage1=1, original3=3, seed0=4, seed1=1, seed2=4)


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Evidence:
    def __init__(self, workspace):
        self.sources = {}
        path = Path(workspace)/'scripts/production/packing_diagnosis/evidence.py'
        self.bytes(path)
        self.records = load_module(path, 'campaign_record_helpers')
        for path in LAYOUT_HELPERS:
            self.bytes(path)
        self.geometry = load_module(LAYOUT_HELPERS[0], 'campaign_geometry_helpers')
        # The frozen metrics helper imports this one explicit sibling. Restore
        # the caller's module table after import; metrics retains its function.
        previous = sys.modules.get('layout_report')
        sys.modules['layout_report'] = self.geometry
        try:
            self.layout = load_module(LAYOUT_HELPERS[1], 'campaign_layout_helpers')
        finally:
            if previous is None:
                sys.modules.pop('layout_report', None)
            else:
                sys.modules['layout_report'] = previous

    def bytes(self, path):
        path = Path(path).resolve()
        raw = path.read_bytes()
        self.sources[str(path)] = hashlib.sha256(raw).hexdigest()
        return raw

    def json(self, path):
        return json.loads(self.bytes(path))

    def record(self, directory, row, kind):
        self.bytes(directory/row['file'])
        return self.records.decode(self.records.raw_record(directory, row), kind)


def pose_record(pose):
    return dict(translation=[getattr(pose.position, axis) for axis in 'xyz'],
                quaternion_xyzw=[getattr(pose.orientation, axis) for axis in 'xyzw'])


def bind_completed(completed, preparations, execution_checks):
    """Only completed digests joined to matching Execute and Prepare can count.

    Normalized records make this identity boundary testable without ROS nodes.
    Multiple exact owner checks are allowed; contradictory copies fail closed.
    """
    digests = [row['plan_digest'] for row in completed]
    if (len(set(digests)) != len(digests) or any(not value for value in digests)
            or [row['index'] for row in completed] != list(range(1, len(completed)+1))
            or any(row.get('success', True) is not True for row in completed)):
        raise ValueError('COMPLETED_IDENTITY_INVALID')
    boxes = []
    for done in completed:
        key = done['plan_digest']
        prepared = [row for row in preparations if row['plan_digest'] == key]
        issued = [row for row in execution_checks if row['plan_digest'] == key]
        if not prepared or not issued:
            raise ValueError('COMPLETED_WITHOUT_PREPARE_AND_EXECUTE:'+key)
        authority = issued[0]
        for row in prepared + issued:
            if any(row[field] != authority[field] for field in
                   ('world_from_settled_box', 'dimensions', 'candidate_id', 'request_id')):
                raise ValueError('EXECUTE_PREPARE_TARGET_MISMATCH:'+key)
        boxes.append(dict(index=done['index'], plan_digest=key,
            candidate_id=authority['candidate_id'], request_id=authority['request_id'],
            dimensions=authority['dimensions'], world_from_settled_box=authority['world_from_settled_box'],
            execution_checks=[row['source'] for row in issued],
            preparation_sources=[row['source'] for row in prepared]))
    return boxes


def issued_boxes(run, driver, evidence):
    from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
    from luggage_description.payload_geometry.transport import geometry_from_message
    completed = {row['plan_digest'] for row in driver['completed_boxes']}
    prepared, issued = [], []

    def normalized(plan, path):
        return dict(plan_digest=plan.plan_digest, candidate_id=plan.candidate_id,
            request_id=plan.request_id, world_from_settled_box=pose_record(plan.world_from_settled_box),
            dimensions=list(geometry_from_message(plan.predicted_attachment).measured_dimensions_wdh),
            source=str(path.resolve()))

    for row in driver['records']:
        if not row['file'].endswith('prepare_response.cdr'):
            continue
        message = evidence.record(run/'driver', row, PrepareJointOperationV2.Response)
        if message.success and message.plan.plan_digest in completed:
            prepared.append(normalized(message.plan, run/'driver'/row['file']))
    for path in sorted((run/'runtime/execution').glob('*/manifest.json')):
        for row in evidence.json(path)['records']:
            if row['file'].endswith('check_prepared_request.gz'):
                message = evidence.record(path.parent, row, CheckPreparedOperationV2.Request)
                if message.plan.plan_digest in completed:
                    issued.append(normalized(message.plan, path.parent/row['file']))
    return bind_completed(driver['completed_boxes'], prepared, issued)


def transform_pose(pose, container_from_world):
    from luggage_planning.placement_prior.contracts import Transform
    transformed = container_from_world.compose(Transform(
        tuple(pose['translation']), tuple(pose['quaternion_xyzw'])))
    return dict(translation=list(transformed.translation), quaternion_xyzw=list(transformed.quaternion_xyzw))


def commanded_layout(boxes, geometry, container_from_world, helpers):
    rows = []
    for box in boxes:
        pose = transform_pose(box['world_from_settled_box'], container_from_world)
        bottom = float(helpers.geometry.corners(pose, box['dimensions'])[:, 2].min())
        rows.append(dict(box, planned_pose_container=pose,
                         planned_support_height_floor_relative_m=bottom-geometry.floor_z))
    pairs = []
    for index, a in enumerate(rows):
        for b in rows[index+1:]:
            pairs.append(dict(a=a['index'], b=b['index'],
                same_planned_support=abs(a['planned_support_height_floor_relative_m']-
                                         b['planned_support_height_floor_relative_m']) < 1e-8,
                planned_nominal_xy_gap_m=helpers.geometry.footprint(a['planned_pose_container'], a['dimensions']).distance(
                    helpers.geometry.footprint(b['planned_pose_container'], b['dimensions']))))
    layout = dict(geometry=geometry.descriptor(), boxes=rows, pairs=pairs)
    return dict(status='measured' if rows else 'not_evaluated', boxes=rows, pairs=pairs,
        metrics=helpers.layout.metrics(layout),
        authority='completed plan_digest joined to Execute check_prepared_request world_from_settled_box; Prepare agrees',
        frame='container ABSOLUTE coordinates; dimensions are measured sizes',
        interpretation='Nominal measured-dimension footprints at issued targets; not physical mesh gaps.')


def native_unions(rows, start, end, union):
    selected = [row for row in rows if start <= row['start_monotonic_ns']/1e9 < end]
    intervals = []
    groups = {}
    for kind in sorted({row['kind'] for row in selected}):
        group = [row for row in selected if row['kind'] == kind]
        closed = [(max(start, row['start_monotonic_ns']/1e9), min(end, row['end_monotonic_ns']/1e9))
                  for row in group if row.get('end_monotonic_ns') is not None]
        intervals.extend(closed)
        groups[kind] = dict(calls=len(group), timed_calls=len(closed), host_union_s=union(closed),
                            reasons=dict(Counter(str(row.get('reason')) for row in group)))
    return dict(calls=len(selected), timed_calls=len(intervals), host_union_s=union(intervals), kinds=groups,
        status='complete' if len(intervals) == len(selected) else 'partial',
        scope='Calls submitted within this cycle; terminal intervals clipped to the cycle; overlaps unioned.')


def timing_boxes(timing, union):
    """Reduce official fields; parent/child wall times are never added together."""
    output = []
    for box in timing['box_ledger']['boxes']:
        start, end = box['begin'], box.get('end')
        executions = [row for row in timing.get('execution', [])
                      if row['directory'] in box.get('execution_directories', [])]
        stages = [row for execution in executions for row in execution['stages']]
        driver_stages = [row for row in timing.get('driver_stages', [])
                         if start <= row['begin'] and (end is None or row['begin'] < end)]

        def stage_measure(tokens=None):
            chosen = [row for row in stages if tokens is None or
                      any(token in row['stage'].lower() for token in tokens)]
            host = [(row['start_host_ns']/1e9, row['end_host_ns']/1e9)
                    for row in chosen if row.get('host_s') is not None]
            sim = []
            for execution in executions:
                stamps = {row['host_ns']:row['value']['ros_stamp_ns'] for row in execution.get('events', [])
                          if row.get('host_ns') is not None and 'ros_stamp_ns' in row['value']}
                for row in chosen:
                    if row['start_host_ns'] in stamps and row.get('ros_s') is not None:
                        a = stamps[row['start_host_ns']]/1e9
                        sim.append((a, a+row['ros_s']))
            if tokens is not None:
                host += [(row['begin'], row['begin']+row['elapsed_s']) for row in driver_stages
                         if 'elapsed_s' in row and any(token in row['stage'].lower() for token in tokens)]
            return dict(host_union_s=union(host) if host else None,
                        sim_union_s=union(sim) if sim else None,
                        host_intervals=len(host), sim_intervals=len(sim),
                        status='measured' if host else 'not_evaluated',
                        sim_status=('partial' if len(sim) < len(chosen) else 'measured') if sim else 'not_evaluated',
                        scope='Recorded stage intervals; host and ROS intervals have independent coverage.')

        wait_host, wait_sim = [], []
        for execution in executions:
            events = {row['file']:row for row in execution.get('events', [])}
            for window in execution.get('settling', []):
                if window.get('status') != 'measured':
                    continue
                first, last = (events[window[key]] for key in ('first_file', 'stable_file'))
                wait_host.append((first['host_ns']/1e9, last['host_ns']/1e9))
                wait_sim.append((first['value']['stamp_ns']/1e9, last['value']['stamp_ns']/1e9))
        preparations = [dict(request_id=row.get('request_id'), plan_digest=row.get('plan_digest'),
            success=row.get('success'), reason=row.get('reason'), search=row.get('search'),
            host_s=(row['end_host_s']-row['start_host_s']) if row.get('end_host_s') is not None else None)
            for row in box['preparations']]
        output.append(dict(index=box['index'], status=box['status'], placed=box['placed'],
            plan_digest=box.get('plan_digest'), cycle_host_s=box.get('cycle_host_s'),
            prepare_host_s=box.get('prepare_host_s'), preparations=preparations,
            native=(native_unions(timing['native_boundaries'], start, end, union) if end is not None else
                    dict(status='not_evaluated', reason='cycle has no terminal')),
            execution=stage_measure(), observation=stage_measure(('observe', 'observation', 'explore')),
            return_to_ready=stage_measure(('return',)),
            wait=dict(host_union_s=union(wait_host) if wait_host else None,
                sim_union_s=union(wait_sim) if wait_sim else None,
                status='measured' if wait_host else 'not_evaluated',
                scope='First retained settle sample to stable flag only; preceding wait not measured.'),
            driver_stage_host_durations=box['stages'], measurement_status=box['measurement_status']))
    return output


def reference_layout(run, driver, boxes, geometry, evidence):
    """Optional simulator pose reference, strictly offline and separately labelled."""
    from luggage_gazebo.pose_text import parse_pose_samples
    from luggage_msgs.srv import SpawnNextBox
    from luggage_planning.placement_prior.contracts import Transform
    path = run/'reference/summary.json'
    if not path.is_file() or not boxes:
        return dict(status='not_evaluated', reason='no reference or no completed boxes')
    samples = evidence.json(path).get('pose_samples', [])
    if not samples:
        return dict(status='not_evaluated', reason='no final reference sample')
    reference = samples[-1]
    raw = gzip.decompress(evidence.bytes(path.parent/reference['file']))
    if hashlib.sha256(raw).hexdigest() != reference['sha256']:
        raise ValueError('REFERENCE_HASH_MISMATCH')
    text = raw.decode()
    container = parse_pose_samples(text, 'airport_container_real')
    if len(container) != 1:
        return dict(status='not_evaluated', reason='reference container is ambiguous')
    value = container[0][1]
    inverse = Transform(tuple(value[:3]), tuple(value[3:])).inverse()
    referenced = []
    for box in boxes:
        cycles = [row for row in driver.get('cycles', []) if row['index'] == box['index']]
        if len(cycles) != 1 or cycles[0].get('end') is None:
            return dict(status='not_evaluated', reason='completed cycle missing for reference identity')
        cycle = cycles[0]
        spawn = [row for row in driver['records'] if row['file'].endswith('physics_spawn_response.cdr')
                 and cycle['begin'] <= row['wall_monotonic'] <= cycle['end']]
        if len(spawn) != 1:
            return dict(status='not_evaluated', reason='spawn-to-completed-cycle association is ambiguous')
        message = evidence.record(run/'driver', spawn[0], SpawnNextBox.Response)
        samples = parse_pose_samples(text, message.box.id) if message.success else []
        if len(samples) != 1:
            return dict(status='not_evaluated', reason='reference box is missing or ambiguous')
        value = samples[0][1]
        referenced.append(dict(box, model=message.box.id,
            world_from_settled_box=dict(translation=value[:3], quaternion_xyzw=value[3:])))
    result = commanded_layout(referenced, geometry, inverse, evidence)
    result.update(authority='Final simulator pose reference only; measured dimensions retained',
                  frame='simulator container ABSOLUTE; offline reference, never an online input')
    return result


def analyze_case(case, bundle, evidence):
    run = Path(case['evidence'])
    if not (run/'manifest.json').is_file():
        return dict(case=case['id'], status='not_evaluated')
    manifest = evidence.json(run/'manifest.json')
    if not manifest.get('finished_monotonic_ns'):
        return dict(case=case['id'], status='running')
    driver = evidence.json(run/'driver/manifest.json')
    boxes = issued_boxes(run, driver, evidence)
    result = dict(case=case['id'], status='finished', completed_boxes=len(boxes),
        product_outcome=manifest['outcome'], stop_classification=driver.get('stop_classification'),
        reason=driver.get('reason'), capture_complete=manifest.get('capture_complete'),
        missing=manifest.get('missing'), residuals_after=manifest.get('residuals_after'),
        run_host_s=(manifest['finished_monotonic_ns']-manifest['started_monotonic_ns'])/1e9)
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_planning.placement_prior.contracts import Transform
    from scipy.spatial.transform import Rotation
    launch = evidence.json(run/'runtime/launch.json')
    scene_path = Path(launch['resolved']['scene_tf_config'])
    scene_sha = hashlib.sha256(evidence.bytes(scene_path)).hexdigest()
    if bundle['protected_files'].get(str(scene_path)) != scene_sha:
        raise ValueError('SCENE_NOT_BOUND_TO_FROZEN_BUNDLE')
    config = load_scene_tf_config(str(scene_path))
    translation, rpy = origin_in_world(config)
    inverse = Transform(tuple(translation), tuple(Rotation.from_euler('xyz', rpy).as_quat())).inverse()
    geometry = descriptor_from_scene_config(config)
    result['layout'] = commanded_layout(boxes, geometry, inverse, evidence)
    result['simulator_reference'] = reference_layout(run, driver, boxes, geometry, evidence)
    audit = run.parent/'audits'/case['id']
    if not (audit/'timing.json').is_file():
        result['timing'] = dict(status='not_evaluated', reason='official timing audit missing')
    else:
        identity = evidence.json(audit/'identity.json')
        timing = evidence.json(audit/'timing.json')
        for path, field in ((run/'manifest.json', str(run/'manifest.json')),
                            (run/'driver/manifest.json', str(run/'driver/manifest.json')),
                            (audit/'timing.json', 'report_sha256')):
            if identity[field] != hashlib.sha256(evidence.bytes(path)).hexdigest():
                raise ValueError('OFFICIAL_TIMING_IDENTITY_MISMATCH:'+field)
        judge = Path(bundle['workspace'])/'scripts/production/timing_report.py'
        if identity['judge_sha256'] != hashlib.sha256(evidence.bytes(judge)).hexdigest():
            raise ValueError('OFFICIAL_TIMING_JUDGE_IDENTITY_MISMATCH')
        if Path(timing['run']).resolve() != run.resolve():
            raise ValueError('OFFICIAL_TIMING_RUN_MISMATCH')
        completed = {(box['index'], box['plan_digest']) for box in driver['completed_boxes']}
        timed_completed = {(box['index'], box.get('plan_digest')) for box in timing['box_ledger']['boxes']
                           if box['status'] == 'complete' and box['placed']}
        if completed != timed_completed:
            raise ValueError('OFFICIAL_TIMING_COMPLETION_MISMATCH')
        result['timing'] = dict(status=timing['coverage'],
            boxes=timing_boxes(timing, evidence.records.interval_union),
            note='Host and ROS/sim clocks stay separate; native and execution child intervals overlap parent cycle/prepare.')
    return result


def report(bundle_path):
    bundle = json.loads(Path(bundle_path).read_bytes())
    evidence = Evidence(bundle['workspace'])
    evidence.bytes(bundle_path)
    evidence.bytes(__file__)
    result = dict(schema='capacity-geometry-campaign-report-v1', cases=[], baseline_cases=[],
        baseline_counts=BASELINE_COUNTS, target_counts=TARGET_COUNTS,
        physical_maximum='not_evaluated', success_rate='not_evaluated',
        scope='Finite frozen-case completed prefixes and descriptive issued-target geometry, not optimal capacity.')
    groups = [(bundle, result['cases'])]
    baseline_path = bundle.get('baseline', {}).get('bundle')
    if baseline_path:
        if hashlib.sha256(evidence.bytes(baseline_path)).hexdigest() != bundle['baseline']['sha256']:
            raise ValueError('BASELINE_BUNDLE_IDENTITY_MISMATCH')
        groups.append((evidence.json(baseline_path), result['baseline_cases']))
    for campaign, destination in groups:
        for case in campaign['cases']:
            try:
                measured = analyze_case(case, campaign, evidence)
            except (ValueError, KeyError, OSError, AssertionError) as error:
                measured = dict(case=case['id'], status='evidence_invalid', reason=str(error))
            if measured['status'] == 'finished':
                count = measured['completed_boxes']
                measured['baseline_delta'] = count-BASELINE_COUNTS[case['id']]
                measured['target_met'] = count >= TARGET_COUNTS[case['id']]
                if destination is result['baseline_cases'] and count != BASELINE_COUNTS[case['id']]:
                    measured.update(status='evidence_invalid', reason='FROZEN_G7_COUNT_MISMATCH')
            destination.append(measured)
    result['source_sha256'] = evidence.sources
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = report(args.bundle.resolve())
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps([dict(case=row['case'], status=row['status'], completed_boxes=row.get('completed_boxes'))
                      for row in result['cases']]))
    return int(any(row['status'] == 'evidence_invalid' for row in result['cases']+result['baseline_cases']))


if __name__ == '__main__':
    raise SystemExit(main())
