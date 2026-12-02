"""Recompute finite offline gates, preserving every failed attempt's cost."""
import argparse,json,statistics
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--matrix',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();data=json.loads(args.matrix.read_text())
    report=dict(matrix=str(args.matrix.resolve()),complete=data.get('complete',False),
        scope='finite_offline_postprocess; no execution, capacity or reliability claim',
        unchanged_placement=True,arms={},live_qualified=False)
    for arm in ('ompl_totg','drake','trajopt'):
        groups={}
        for group,expected,threshold in [('carry',12,.2),('view',9,0.)]:
            rows=[r for r in data['results'] if r['arm']==arm and r['case'].startswith(group)]
            baseline=[r for r in data['results'] if r['arm']=='original' and r['case'].startswith(group)]
            complete=(report['complete'] and len(rows)==len(baseline)==expected and
                      all(r.get('certified',False) and r.get('net_cost_s') is not None for r in rows) and
                      all(r.get('certified',False) for r in baseline))
            values=[(r['original_duration_s']-r['net_cost_s'])/r['original_duration_s']
                    for r in rows if r.get('net_cost_s') is not None]
            median=statistics.median(values) if values else None
            passed=complete and median is not None and (median>=threshold if group=='carry' else median>threshold)
            groups[group]=dict(observed=len(rows),expected=expected,adopted=sum(r.get('adopted',False) for r in rows),
                median_paired_net_cost_improvement=median,
                aggregation='median of (original duration - final duration - all optimization overhead) / original duration',
                outcome='pass' if passed else 'fail' if complete else 'not_evaluated',
                cases={case:[{k:r.get(k) for k in ('seed','status','reason','duration_s','wall_s','net_cost_s')}
                    for r in rows if r['case']==case] for case in sorted({r['case'] for r in rows})})
        report['arms'][arm]=groups
    report['selected_offline_arm']=next((arm for arm,g in report['arms'].items()
        if all(v['outcome']=='pass' for v in g.values())),None)
    args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(complete=report['complete'],selected_offline_arm=report['selected_offline_arm'],
        arms={a:{g:{k:v[k] for k in ('observed','adopted','median_paired_net_cost_improvement','outcome')}
            for g,v in groups.items()} for a,groups in report['arms'].items()})))


if __name__=='__main__':main()
