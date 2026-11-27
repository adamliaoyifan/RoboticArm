#!/usr/bin/env python3
"""Compare captured completed three-box prefixes; never read later CDRs or rescore."""
import argparse
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def snapshot_bytes(evidence, capture):
    for row in capture['sources']:
        raw = evidence.bytes(row['snapshot'])
        if len(raw) != row['bytes'] or hashlib.sha256(raw).hexdigest() != row['sha256']:
            raise ValueError('CAPTURE_SNAPSHOT_CHANGED')


def recorded_search(trace, start, end, candidate, timing, union):
    """Keep old missing certificate/selector trace unknown; read shared incumbents."""
    tags = Counter(row[0] for row in trace)
    if tags['certified_layout_selection']:
        return timing.summarize(trace, start, end, candidate, union)
    incumbents = [dict(candidate_id=row[1], score=timing.score_record(row[2]),
                       host_s=row[3], since_request_s=row[3]-start)
                  for row in trace if row[0] == 'incumbent']
    if not incumbents or incumbents[-1]['candidate_id'] != candidate:
        raise ValueError('RECORDED_WINNER_DISAGREES_WITH_COMPLETED_PLAN')
    def single(tag):
        rows = [row for row in trace if row[0] == tag]
        if len(rows) != 1:
            raise ValueError('EXACT_ONE_TRACE_TAG_REQUIRED:'+tag)
        return rows[0]
    search_end = single('search_finished')[1]
    first = incumbents[0]['host_s']
    if not start <= first <= search_end <= end:
        raise ValueError('SEARCH_CLOCK_ORDER_INVALID')
    hints = {row[1]:row[2] for row in trace if row[0] == 'placement_layout'}
    changes = {key:dict(first=incumbents[0]['score'][key], final=incumbents[-1]['score'][key],
                       delta=incumbents[-1]['score'][key]-incumbents[0]['score'][key])
               for key in timing.SCORE_FIELDS[:-1]
               if incumbents[0]['score'][key] != incumbents[-1]['score'][key]}
    return dict(request_host_s=end-start, first_certified_since_request_s=first-start,
        improvement_search_s=search_end-first, final_winner_to_search_end_s=search_end-incumbents[-1]['host_s'],
        incumbents=incumbents, incumbent_updates=len(incumbents),
        first_to_final_changed_score_fields=changes, search_completion=single('search_completion')[1],
        first_layout_hint=hints.get(incumbents[0]['candidate_id']), final_layout_hint=hints.get(candidate),
        certified_records_count=None, selection_records=None,
        missing='G7 does not record certified_layout_score or certified_layout_selection. Incumbent changes are observed; full certificate order/bands are unknown.')


def figure(cases, geometries, helpers, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    from shapely.ops import nearest_points
    from luggage_description.container_geometry import y_bounds_at_z
    colors = ['#3178b5', '#df8028', '#3e9362']
    fig, axes = plt.subplots(1, 2, figsize=(12, 8.2), layout='constrained')
    for ax, label, title in zip(axes, ('old', 'new'), ('Frozen G7 seed0 prefix', 'New seed0 captured prefix')):
        layout = cases[label]['layout']; geometry = geometries[label]
        low, high = y_bounds_at_z(geometry, geometry.floor_z)
        ax.add_patch(Rectangle((-geometry.half_x, low), 2*geometry.half_x, high-low,
            facecolor='#f5f5f3', edgecolor='#303942', linewidth=1.7))
        polygons = {}
        for box in layout['boxes']:
            polygon = helpers[label].geometry.footprint(box['planned_pose_container'], box['dimensions'])
            polygons[box['index']] = polygon
            ax.add_patch(Polygon(list(polygon.exterior.coords), facecolor=colors[box['index']-1],
                edgecolor='#28343f', alpha=.72, linewidth=1.2))
            ax.text(polygon.centroid.x, polygon.centroid.y, str(box['index']), ha='center', va='center',
                fontsize=17, fontweight='bold', color='white')
        for pair in layout['pairs']:
            a, b = nearest_points(polygons[pair['a']], polygons[pair['b']])
            ax.plot([a.x, b.x], [a.y, b.y], color='#555b62', linestyle='--', linewidth=1.1)
            ax.text((a.x+b.x)/2, (a.y+b.y)/2, f"{pair['planned_nominal_xy_gap_m']*1000:.1f} mm",
                fontsize=9, ha='center', va='center', bbox=dict(facecolor='white', alpha=.9, edgecolor='none', pad=2))
        ax.annotate('Opening (-X)', xy=(-geometry.half_x, (low+high)/2),
            xytext=(-geometry.half_x-.12, (low+high)/2), rotation=90, ha='center', va='center',
            arrowprops=dict(arrowstyle='->', color='#555b62'), fontsize=9)
        ax.set(xlim=(-geometry.half_x-.20, geometry.half_x+.10), ylim=(low-.12, high+.12),
            xlabel='Container X (m)', ylabel='Container Y (m)')
        ax.set_aspect('equal'); ax.grid(alpha=.15)
        metrics = layout['metrics']; gaps = metrics['gap_summary']
        ax.set_title(title+f"\n3 completed / {metrics['floor_boxes']} floor targets", fontsize=14, pad=13)
        ax.text(.5, -.12, f"Nominal gaps: min {gaps['min']*1000:.1f} / median {gaps['median']*1000:.1f} / max {gaps['max']*1000:.1f} mm\n"
            f"Nominal footprint / floor: {metrics['nominal_floor_utilization']*100:.2f}%",
            transform=ax.transAxes, ha='center', va='top', fontsize=10)
    fig.suptitle('First three completed Execute-issued targets + measured nominal dimensions', fontsize=15)
    fig.supxlabel('Container XY; floor Z = 0.53 m. Distances are nominal projected footprint gaps.\n'
        'Later boxes, unexecuted candidates, simulator reference and physical mesh clearance are excluded.', fontsize=10)
    fig.savefig(output, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-prefix', type=Path, required=True)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    campaign_path = here.parents[1]/'engineering/campaign_report.py'
    timing_path = here.parent/'analysis_prepare/analyze_completed_prepare.py'
    campaign = load(campaign_path, 'seed0_frozen_campaign')
    timing = load(timing_path, 'seed0_prepare_diagnostic')
    capture = json.loads((here/'capture.json').read_text())
    new_bundle = json.loads(Path(capture['new']['bundle']).read_text())
    if new_bundle['protected_files'].get(str(campaign_path)) != hashlib.sha256(campaign_path.read_bytes()).hexdigest():
        raise ValueError('REPORT_HELPER_NOT_FROZEN')
    from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
    from luggage_description.payload_geometry.transport import geometry_from_message
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_planning.placement_prior.contracts import Transform
    from scipy.spatial.transform import Rotation
    cases, inputs, helpers, geometries = {}, {}, {}, {}
    for label in ('old', 'new'):
        cap = capture[label]; bundle = json.loads(Path(cap['bundle']).read_text())
        e = campaign.Evidence(bundle['workspace']); helpers[label] = e
        for path in (Path(__file__), campaign_path, timing_path, here/'capture.json', Path(cap['bundle'])):
            e.bytes(path)
        snapshot_bytes(e, cap)
        driver = e.json(here/(label+'_driver_manifest.json'))
        completed = cap['completed_prefix']
        if len(completed) != 3 or driver['completed_boxes'][:3] != completed:
            raise ValueError('EXACT_CAPTURED_THREE_BOX_PREFIX_REQUIRED')
        digests = {row['plan_digest']:row['index'] for row in completed}
        run = Path(cap['run']); prepared, issued, searches = [], [], []
        def normalized(plan, path):
            return dict(plan_digest=plan.plan_digest, candidate_id=plan.candidate_id, request_id=plan.request_id,
                world_from_settled_box=campaign.pose_record(plan.world_from_settled_box),
                dimensions=list(geometry_from_message(plan.predicted_attachment).measured_dimensions_wdh), source=str(path))
        # Apply the captured cutoff before opening any response: later box CDRs are never decoded.
        responses = [row for row in driver['records'] if row['file'].endswith('_prepare_response.cdr')
                     and row['wall_monotonic'] <= cap['last_cycle_end_host_s']]
        for row in responses:
            response = e.record(run/'driver', row, PrepareJointOperationV2.Response)
            if not response.success or response.plan.plan_digest not in digests:
                continue
            request_row = max((r for r in driver['records'] if r['file'].endswith('_prepare_request.cdr')
                and r['wall_monotonic'] < row['wall_monotonic']), key=lambda r:r['wall_monotonic'])
            request = e.record(run/'driver', request_row, PrepareJointOperationV2.Request)
            if request.request_id != response.plan.request_id:
                raise ValueError('PREPARE_REQUEST_IDENTITY_MISMATCH')
            result = recorded_search(json.loads(response.trace_json), request_row['wall_monotonic'],
                row['wall_monotonic'], response.plan.candidate_id, timing, e.records.interval_union)
            stages = [r for r in driver['stages'] if r.get('stage', '').endswith('_prepare')
                and r.get('begin', float('inf')) <= request_row['wall_monotonic']
                and r.get('begin', 0)+r.get('elapsed_s', 0) >= row['wall_monotonic']]
            if len(stages) != 1:
                raise ValueError('EXACT_COMPLETED_PREPARE_STAGE_REQUIRED')
            result.update(index=digests[response.plan.plan_digest], plan_digest=response.plan.plan_digest,
                driver_prepare_s=stages[0]['elapsed_s'], response_source=str(run/'driver'/row['file']))
            searches.append(result); prepared.append(normalized(response.plan, run/'driver'/row['file']))
        if sorted(row['index'] for row in searches) != [1, 2, 3]:
            raise ValueError('EXACT_THREE_SUCCESSFUL_COMPLETED_PREPARES_REQUIRED')
        for execution in cap['execution']:
            directory = Path(execution['directory']); manifest = e.json(execution['manifest'])
            for row in manifest['records']:
                if not row['file'].endswith('check_prepared_request.gz'):
                    continue
                message = e.record(directory, row, CheckPreparedOperationV2.Request)
                if message.plan.plan_digest != execution['plan_digest']:
                    raise ValueError('EXECUTION_OWNER_DIGEST_MISMATCH')
                issued.append(normalized(message.plan, directory/row['file']))
        boxes = campaign.bind_completed(completed, prepared, issued)
        scene = Path(e.json(here/(label+'_launch.json'))['resolved']['scene_tf_config'])
        if hashlib.sha256(e.bytes(scene)).hexdigest() != bundle['protected_files'].get(str(scene)):
            raise ValueError('SCENE_NOT_FROZEN')
        config = load_scene_tf_config(str(scene)); translation, rpy = origin_in_world(config)
        inverse = Transform(tuple(translation), tuple(Rotation.from_euler('xyz', rpy).as_quat())).inverse()
        geometry = descriptor_from_scene_config(config); geometries[label] = geometry
        layout = campaign.commanded_layout(boxes, geometry, inverse, e)
        cases[label] = dict(run=str(run), product_revision=bundle['product_revision'], completed_prefix=completed,
            cutoff_host_s=cap['last_cycle_end_host_s'], layout=layout, preparations=searches)
        inputs.update(e.sources)
    result = dict(schema='seed0-captured-completed-prefix-comparison-v1', cases=cases, inputs=inputs,
        controls=timing.self_check(helpers['new'].records.interval_union),
        scope='Exactly three completed boxes per run; no later response, full metrics, future box sequence, simulator reference, rescoring or RPC.',
        score_interpretation='Recorded per-request scores describe each observed snapshot. Different observed grids and payload measurements prevent causal comparison of raw counts across runs.',
        gap_interpretation='Score observed_side_gap_m uses ownerless occupied grid faces, not the completed-box pair distances. Nominal Execute targets are not physical post-settle mesh clearance.',
        capacity='not_evaluated: finite prefix comparison; no capacity attribution or online feedback')
    timing.save(Path(str(args.output_prefix)+'.json'), result)
    figure(cases, geometries, helpers, Path(str(args.output_prefix)+'.png'))
    print(json.dumps(dict(inputs=len(inputs), cases={label:dict(metrics=case['layout']['metrics'],
        searches=[dict(index=r['index'], prepare_s=r['driver_prepare_s'], first_s=r['first_certified_since_request_s'],
            improvement_s=r['improvement_search_s'], incumbent_updates=r['incumbent_updates'],
            final_score=r['incumbents'][-1]['score'], changed=r['first_to_final_changed_score_fields'],
            stop=r['search_completion']['terminal_reason']) for r in case['preparations']])
        for label, case in cases.items()}), indent=2))


if __name__ == '__main__':
    main()
