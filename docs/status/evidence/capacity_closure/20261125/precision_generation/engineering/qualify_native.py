"""Actual installed outputs must match the qualified prototype's XYZ bytes."""
import base64
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction')
OUT=Path(__file__).resolve().parent/'native'
spec=importlib.util.spec_from_file_location('frames',ROOT/'qualify_canvas_control.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
cases=json.loads((OUT/'plan.json').read_text())['cases']
rows=[]
for case,reference in cases.items():
    installed=m.frames(OUT/case);prototype=m.frames(Path(reference))
    assert len(installed)==len(prototype)==3
    for i, pair in enumerate(zip(installed,prototype)):
        (a,af),(b,bf)=pair
        cloud=json.loads((OUT/case/('cloud.json' if i==0 else f'cloud{i+1:02}.json')).read_text())
        field=next(f for f in cloud['field'] if f['name']=='intensity')
        intensity=np.ndarray(af.shape,dtype='<f4',buffer=base64.b64decode(cloud['data']),offset=field['offset'],strides=(cloud['rowStep'],cloud['pointStep']))
        row=dict(case=case,frame=i+1,mask_equal=bool(np.array_equal(af,bf)),
            xyz_exact=bool(np.array_equal(a[af&bf],b[af&bf])),finite=int(af.sum()),
            intensity_preserved=bool(np.all(intensity[af]==0)))
        row['passed']=row['mask_equal'] and row['xyz_exact'] and row['finite']>0 and row['intensity_preserved']
        rows.append(row)
result=dict(passed=all(r['passed'] for r in rows),controls=rows,scored_units=0)
(OUT/'verdict.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
raise SystemExit(0 if result['passed'] else 1)
