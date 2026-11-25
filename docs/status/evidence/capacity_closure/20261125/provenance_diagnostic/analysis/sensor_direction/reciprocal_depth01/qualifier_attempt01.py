"""Apply unchanged numerical gates to first-pass depth intervention."""
import base64
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'reciprocal_depth01'
spec=importlib.util.spec_from_file_location('geometry',ROOT/'measure_projection_control.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
rows=[]
for case in ('plane','old_plane'):
    folder=OUT/case
    pose,rotation,floor,truth,known,_,_,_=m.scene(folder)
    reference=m.frames(ROOT/'projection_ab01'/('nearest_'+case))
    center=np.array([.385,-.215]) if case=='old_plane' else np.array([.4664238147512805,-.5590820042791693])
    for i,((xyz,finite),(old,old_finite)) in enumerate(zip(m.frames(folder),reference))):
        cloud=json.loads((folder/('cloud.json' if i==0 else f'cloud{i+1:02}.json')).read_text())
        field=next(f for f in cloud['field'] if f['name']=='intensity')
        flag=np.ndarray(finite.shape,dtype='<f4',buffer=base64.b64decode(cloud['data']),
            offset=field['offset'],strides=(cloud['rowStep'],cloud['pointStep']))
        fit=known&finite&(flag==1)
        common=known&finite&old_finite
        with np.errstate(invalid='ignore'):
            world=xyz.astype(float)@rotation.T+pose[:3]
            delta=np.abs(np.linalg.norm(xyz.astype(float),axis=-1)-truth)-np.abs(np.linalg.norm(old.astype(float),axis=-1)-truth)
        roi=known&finite&(np.abs(world[...,:2]-center)<.1).all(axis=-1)
        regression=np.argwhere(common&(delta>.00002))
        normal=np.abs(world[...,2][fit]-floor)
        heights=np.abs(world[...,2][roi]-floor)
        row=dict(case=case,frame=i+1,mask_equal=bool(np.array_equal(finite,old_finite)),
            fit_samples=int(fit.sum()),ROI_samples=int(roi.sum()),
            plane_normal_max_m=float(normal.max()) if len(normal) else None,
            ROI_max_m=float(heights.max()) if len(heights) else None,
            range_error_increase_max_m=float(delta[common].max()) if common.any() else None,
            regression_keys=regression.tolist())
        row['passed']=bool(row['mask_equal'] and len(normal) and len(heights) and
            normal.max()<=.00002 and heights.max()<=.00002 and len(regression)==0)
        rows.append(row)
result=dict(passed=all(r['passed'] for r in rows),controls=rows,scored_units=0,
    product='not_evaluated',scope='two planes; real obstacles and other shapes still required')
(OUT/'verdict.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
raise SystemExit(0 if result['passed'] else 1)
