"""Evaluate all frames of the bounded nine-texel fit intervention."""
import base64
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('geometry',ROOT/'measure_projection_control.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
rows=[]
for case in ('plane','old_plane'):
    folder=ROOT/'fit_control01'/case
    pose,rotation,floor,truth,known,_,_,_=m.scene(folder)
    baseline=m.frames(ROOT/'projection_ab01'/('nearest_'+case))
    for i,((xyz,valid),(old,old_valid)) in enumerate(zip(m.frames(folder),baseline)):
        name='cloud.json' if i==0 else f'cloud{i+1:02}.json'
        cloud=json.loads((folder/name).read_text())
        intensity=next(f for f in cloud['field'] if f['name']=='intensity')
        flag=np.ndarray(valid.shape,dtype='<f4',buffer=base64.b64decode(cloud['data']),
            offset=intensity['offset'],strides=(cloud['rowStep'],cloud['pointStep']))
        fallback=valid&old_valid&(flag==-1)
        fit=valid&known&(flag==1)
        common=known&valid&old_valid
        with np.errstate(invalid='ignore'):
            world=xyz.astype(float)@rotation.T+pose[:3]
            delta=np.abs(np.linalg.norm(xyz.astype(float),axis=-1)-truth)-np.abs(np.linalg.norm(old.astype(float),axis=-1)-truth)
        errors=np.abs(world[...,2][fit]-floor)
        regressions=np.argwhere(common&(delta>.00002))
        row=dict(case=case,frame=i+1,mask_equal=bool(np.array_equal(valid,old_valid)),
            fallback_samples=int(fallback.sum()),fallback_exact=bool(np.array_equal(xyz[fallback],old[fallback])),
            fit_samples=int(fit.sum()),plane_normal_max_m=float(errors.max()),
            range_error_increase_max_m=float(delta[common].max()),regression_keys=regressions.tolist())
        row['pass']=bool(row['mask_equal'] and row['fallback_exact'] and row['fallback_samples']>0 and errors.max()<=.00002 and len(regressions)==0)
        rows.append(row)
result=dict(passed=all(r['pass'] for r in rows),controls=rows,scored_units=0)
(ROOT/'fit_control01/verdict.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
raise SystemExit(0 if result['passed'] else 1)
