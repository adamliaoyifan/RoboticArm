"""Read-only analysis of a terminal frozen GEN8 case, with exact subprocess exits."""
import argparse,json,subprocess,hashlib
from pathlib import Path
W=Path.cwd();R=W/'docs/status/evidence/final_qualification/20261119';p=argparse.ArgumentParser();p.add_argument('--seed',type=int,required=True);a=p.parse_args();run=R/'claude_g8'/f'capacity-{a.seed}';manifest=json.loads((run/'manifest.json').read_text());assert manifest.get('finished_at'),'not terminal';out=R/'root_g8_analysis'/f'seed{a.seed}';out.mkdir();commands=[]
def invoke(name,args):
 cmd=[str(W/'scripts/production/run.sh'),'python3',*map(str,args)]
 with (out/(name+'.log')).open('w') as log:process=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
 row=dict(argv=cmd,exit_code=process.returncode);commands.append(row);(out/'commands.json').write_text(json.dumps(commands,indent=2));assert process.returncode==0,(name,process.returncode)
invoke('sequence',[R/'root_g8_analysis/trace_ledger.py','--run',run,'--output',out/'sequence'])
invoke('layout',[R/'root_layout_analysis/observed_layout.py','--run',run,'--archive-dir',R/'evidence_repair/packing_kernel01','--output',out/'layout.json'])
invoke('layout_render',[R/'root_layout_analysis/render_layout.py','--input',out/'layout.json','--output',out/'layout.png'])
timing=R/'claude_g8'/f'timing-capacity-{a.seed}.json'
if timing.exists():invoke('motion',[R/'root_timing_analysis/observed_motion.py','--timing',timing,'--output',out/'motion.json'])
ledger=json.loads((out/'sequence/ledger.json').read_text());layout=json.loads((out/'layout.json').read_text());summary=dict(run=str(run),completed_boxes=len(ledger['completed_boxes']),spawned_boxes=ledger['spawned_boxes'],outcome=ledger['outcome'],stop_classification=ledger['stop_classification'],boxes=[{k:b[k] for k in ('index','spawn','success','reason','distinct_attempt_count','admission_reasons','search_evidence','timings_nested_s')} for b in ledger['boxes']],floor_footprint_fraction=layout['observed_footprint_fraction_of_native_floor_units'],first_planned_stack=layout['first_planned_stack'],floor_pair_gaps=layout['floor_pair_gaps'],support=[{k:b[k] for k in ('index','native_support_ratio','observed_bottom_minus_floor_m')} for b in layout['boxes']],capture_complete=manifest['capture_complete'],missing=manifest['missing'],reference_audit=manifest['reference_audit']['verdict'],failure_window=manifest['failure_window'],script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest());(out/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps({k:summary[k] for k in ('completed_boxes','stop_classification','floor_footprint_fraction','first_planned_stack','capture_complete','missing')}))
