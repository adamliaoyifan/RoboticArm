"""Apply frozen paired comparative criteria before spending any native request."""
import hashlib
import json
from pathlib import Path
import numpy as np

R=Path(__file__).resolve().parent
P=R.parent/'preview_map_followup'
sha=lambda path:hashlib.sha256(path.read_bytes()).hexdigest()
matrix_path=R/'camera_origins.json'
camera_freeze=json.loads((R/'matrix_freeze.json').read_text())
assert camera_freeze['sha256']==sha(matrix_path)
matrix=json.loads(matrix_path.read_text())
sensors=json.loads((R/'coupled_views.json').read_text())
domains=json.loads((R/'domains.json').read_text())
prior=json.loads((P/'preview_gain.json').read_text())
assert matrix['complete'] and matrix['pure_refinements']==4 and sensors['complete']
for name,domain in prior['domains'].items():
    assert domains['keys'][name]==domain['keys']
assert sensors['cells'][0]['case']=='baseline'
rows=[]
for cell in matrix['cells']:
    row=dict(case=cell['case'],matrix_order=cell['matrix_order'],qualified=False)
    if cell['joints'] is None:
        row['exclusion']='local_refinement_not_converged'
    else:
        view=next(c for c in sensors['cells'] if c['case']==cell['case'])
        for name in ['floor','volume','witness']:
            unknown=np.array(prior['domains'][name]['unknown_mask'],dtype=bool)
            mask=np.array(view['domains'][name]['union_mask'],dtype=bool)
            base=np.array(sensors['cells'][0]['domains'][name]['union_mask'],dtype=bool)
            row[name]=dict(unknown_denominator=int(unknown.sum()),potential=int((mask&unknown).sum()),
                          gained=int((mask&~base&unknown).sum()),lost=int((base&~mask&unknown).sum()))
        if cell['case']=='baseline':
            assert row['floor']['potential']==124 and row['volume']['potential']==3417
            row['exclusion']='baseline_reference'
        else:
            row['qualified']=(row['floor']['potential']>124 and row['volume']['potential']>=3417)
            row['exclusion']=None if row['qualified'] else 'paired_floor_volume_comparison_not_met'
        row['joint_travel_l1_rad']=cell['joint_travel_l1_rad']
    rows.append(row)
eligible=sorted([r for r in rows if r['qualified']],key=lambda r:(-r['floor']['potential'],
                -r['volume']['potential'],r['joint_travel_l1_rad'],r['matrix_order']))
freeze=dict(schema='balanced_native_freeze_v1',file='camera_origins.json',sha256=sha(matrix_path),
            coupled_sha256=sha(R/'coupled_views.json'),prior_sha256=sha(P/'preview_gain.json'),
            native_candidate_order=[r['case'] for r in eligible[:2]],maximum_native_calls=2,
            criteria=dict(floor_unknown_strictly_above=124,volume_unknown_at_least=3417),
            comparisons=rows,physical_actions=0,not_a_detection_or_capacity_claim=True)
(R/'native_freeze.json').write_text(json.dumps(freeze,indent=2)+'\n')
print(json.dumps(freeze))
