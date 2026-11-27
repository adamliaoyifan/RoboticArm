#!/usr/bin/env python3
"""Frozen-helper single-case comparison and completed-target XY figure only."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import statistics
import sys


def module(path,name):
    spec=importlib.util.spec_from_file_location(name,path)
    value=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def figure(cases, geometries, helpers, prefix):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    from shapely.ops import nearest_points
    from luggage_description.container_geometry import y_bounds_at_z
    fig,axes=plt.subplots(1,2,figsize=(12,8.2),layout='constrained')
    colors=['#3178b5','#df8028','#3e9362']
    for ax,label,title in zip(axes,('old','new'),('Frozen G7 original3','New original3')):
        layout=cases[label]['layout'];g=geometries[label]
        low,high=y_bounds_at_z(g,g.floor_z)
        ax.add_patch(Rectangle((-g.half_x,low),2*g.half_x,high-low,
                              facecolor='#f5f5f3',edgecolor='#303942',linewidth=1.7))
        polygons={}
        for box in layout['boxes']:
            p=helpers[label].geometry.footprint(box['planned_pose_container'],box['dimensions'])
            polygons[box['index']]=p
            ax.add_patch(Polygon(list(p.exterior.coords),facecolor=colors[box['index']-1],
                                 edgecolor='#28343f',alpha=.72,linewidth=1.2))
            ax.text(p.centroid.x,p.centroid.y,str(box['index']),ha='center',va='center',
                    fontsize=17,fontweight='bold',color='white')
        for pair in layout['pairs']:
            a,b=nearest_points(polygons[pair['a']],polygons[pair['b']])
            ax.plot([a.x,b.x],[a.y,b.y],color='#555b62',linestyle='--',linewidth=1.1)
            ax.text((a.x+b.x)/2,(a.y+b.y)/2,
                    f"{pair['planned_nominal_xy_gap_m']*1000:.1f} mm",fontsize=9,
                    ha='center',va='center',bbox=dict(facecolor='white',alpha=.9,edgecolor='none',pad=2))
        ax.annotate('Opening (-X)',xy=(-g.half_x,(low+high)/2),
                    xytext=(-g.half_x-.12,(low+high)/2),rotation=90,ha='center',va='center',
                    arrowprops=dict(arrowstyle='->',color='#555b62'),fontsize=9)
        ax.set(xlim=(-g.half_x-.20,g.half_x+.10),ylim=(low-.12,high+.12),
               xlabel='Container X (m)',ylabel='Container Y (m)')
        ax.set_aspect('equal');ax.grid(alpha=.15)
        gaps=layout['metrics']['gap_summary']
        ax.set_title(title+'\n3 completed / 3 floor targets',fontsize=14,pad=13)
        ax.text(.5,-.12,f"Nominal gaps: min {gaps['min']*1000:.1f} / median {gaps['median']*1000:.1f} / max {gaps['max']*1000:.1f} mm\n"
                f"Nominal footprint / floor: {layout['metrics']['nominal_floor_utilization']*100:.2f}%",
                transform=ax.transAxes,ha='center',va='top',fontsize=10)
    fig.suptitle('Completed Execute-issued settled targets + measured nominal dimensions',fontsize=16)
    fig.supxlabel('Container XY, floor at Z = 0.53 m. Dashed distances are nominal projected footprint gaps.\n'
                  'No unexecuted candidate, simulator-reference pose or physical mesh clearance is drawn.',fontsize=10)
    fig.savefig(str(prefix)+'.png',dpi=180)
    fig.savefig(str(prefix)+'.svg')
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--new-bundle',type=Path,required=True)
    parser.add_argument('--old-bundle',type=Path,required=True)
    parser.add_argument('--output-prefix',type=Path,required=True)
    args=parser.parse_args()
    here=Path(__file__).resolve().parent
    base=here.parents[1]
    report_path=base/'engineering/campaign_report.py'
    new_bundle=json.loads(args.new_bundle.read_text())
    if new_bundle['protected_files'].get(str(report_path))!=sha(report_path):
        raise ValueError('REPORT_HELPER_NOT_FROZEN')
    campaign=module(report_path,'original3_frozen_campaign')
    cases,helpers,geometries,inputs={},{},{},{}
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_description.container_geometry import descriptor_from_scene_config
    for label,path in (('old',args.old_bundle),('new',args.new_bundle)):
        bundle=json.loads(path.read_text());e=campaign.Evidence(bundle['workspace'])
        e.bytes(path);e.bytes(report_path);e.bytes(Path(__file__))
        case=next(row for row in bundle['cases'] if row['id']=='original3')
        result=campaign.analyze_case(case,bundle,e)
        if result.get('completed_boxes')!=3 or result['timing']['status']!='complete':
            raise ValueError('COMPLETE_THREE_BOX_CASE_AND_OFFICIAL_TIMING_REQUIRED')
        original=e.json(here/(label+'_case.json'))
        if original['result']!=result:
            raise ValueError('ORIGINAL_SINGLE_CASE_SNAPSHOT_DRIFT')
        launch=e.json(Path(case['evidence'])/'runtime/launch.json')
        g=descriptor_from_scene_config(load_scene_tf_config(launch['resolved']['scene_tf_config']))
        cases[label]=result;helpers[label]=e;geometries[label]=g
        inputs.update(e.sources)
    reference={}
    for label,result in cases.items():
        data=result['simulator_reference']
        if data['status']!='measured':
            reference[label]=dict(status='not_evaluated',reason=data.get('reason'))
            continue
        distances=[];pairs=[]
        for pair in data['pairs']:
            a,b=(next(row for row in data['boxes'] if row['index']==pair[key]) for key in ('a','b'))
            distance=helpers[label].geometry.footprint(a['planned_pose_container'],a['dimensions']).distance(
                helpers[label].geometry.footprint(b['planned_pose_container'],b['dimensions']))
            if abs(distance-pair['planned_nominal_xy_gap_m'])>1e-12:
                raise ValueError('REFERENCE_PAIR_PROJECTION_DISAGREES')
            pairs.append(dict(a=pair['a'],b=pair['b'],xy_projection_gap_m=distance));distances.append(distance)
        reference[label]=dict(status='measured',pairs=pairs,
            summary=dict(min=min(distances),median=statistics.median(distances),max=max(distances)),
            bottom_minus_floor_m=[row['planned_support_height_floor_relative_m'] for row in data['boxes']],
            scope='Final simulator poses with the same measured nominal sizes; XY projection only, without support grouping.',
            ground_contact_and_stacking='not_evaluated: frozen exact-bottom grouping is not qualified for reference pose plus measured-size offsets',
            physical_mesh_clearance='not_evaluated')
    # Extra third-box timing comes from the same verified completed response.
    path=here.parent/'analysis_prepare/analyze_completed_prepare.py'
    diagnostic=module(path,'original3_prepare_diagnostic');inputs[str(path)]=sha(path)
    e=helpers['new'];run=Path(cases['new']['run']) if 'run' in cases['new'] else Path(next(
        row['evidence'] for row in new_bundle['cases'] if row['id']=='original3'))
    driver=e.json(run/'driver/manifest.json')
    from luggage_msgs.srv import PrepareJointOperationV2
    third=None
    for row in driver['records']:
        if not row['file'].endswith('_prepare_response.cdr'):continue
        response=e.record(run/'driver',row,PrepareJointOperationV2.Response)
        if response.plan.plan_digest!=driver['completed_boxes'][2]['plan_digest']:continue
        request=max((r for r in driver['records'] if r['file'].endswith('_prepare_request.cdr')
            and r['wall_monotonic']<row['wall_monotonic']),key=lambda r:r['wall_monotonic'])
        third=diagnostic.summarize(json.loads(response.trace_json),request['wall_monotonic'],
            row['wall_monotonic'],response.plan.candidate_id,e.records.interval_union)
    if third is None:raise ValueError('THIRD_COMPLETED_PREPARE_MISSING')
    inputs.update(e.sources)
    result=dict(schema='original3-old-new-completed-comparison-v1',cases=cases,
        nominal_pair_gap_source='Completed digest + Execute check_prepared_request settled target; Prepare agrees; measured dimensions.',
        simulator_reference_xy=reference,third_prepare=third,
        geometry={label:g.descriptor() for label,g in geometries.items()},inputs=inputs,
        scope='One old and one new original3 case, three completed each. No capacity maximum or causal attribution.',
        report_limitation='Frozen reference metrics use |bottom-floor|<=1e-6 for grounded and 1e-8 for common support. Those support/floor fields are unqualified for reference poses combined with measured nominal dimensions; originals preserved, no tolerance changed.')
    output=Path(str(args.output_prefix)+'.json')
    with output.open('x') as stream:json.dump(result,stream,indent=2);stream.write('\n')
    figure(cases,geometries,helpers,args.output_prefix)
    print(json.dumps(dict(output=str(output),inputs=len(inputs),
        nominal={label:result['layout']['metrics']['gap_summary'] for label,result in cases.items()},
        reference=reference,third_prepare=dict(first_s=third['first_certified_since_request_s'],
            improvement_s=third['improvement_search_s'],stop=third['search_completion']['terminal_reason'],
            winner_changes=third['incumbent_updates'],prefilter=third['prefilter'])),indent=2))


if __name__=='__main__':main()
