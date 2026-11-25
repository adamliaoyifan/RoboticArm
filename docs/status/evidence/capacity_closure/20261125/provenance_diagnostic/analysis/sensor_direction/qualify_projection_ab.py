"""Check interpolation at equal calibration, retaining old failed comparisons."""
import base64
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('geometry',ROOT/'measure_projection_control.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def intensity(folder,index):
    name='cloud.json' if index==0 else f'cloud{index+1:02}.json'
    cloud=json.loads((folder/name).read_text())
    field=next(f for f in cloud['field'] if f['name']=='intensity')
    return np.ndarray((cloud['height'],cloud['width']),dtype='<f4',
        buffer=base64.b64decode(cloud['data']),offset=field['offset'],
        strides=(cloud['rowStep'],cloud['pointStep']))

rows=[]
for case in ('plane','raised','old_plane','old_raised','aligned_raised'):
    nearest=ROOT/'projection_ab01'/('nearest_'+case)
    candidate=ROOT/'projection_ab01'/('interpolated_'+case)
    pose,rotation,floor,truth,known,interior,_,_=m.scene(candidate)
    center=np.array([.385,-.215]) if case.startswith('old_') else np.array([.4664238147512805,-.5590820042791693])
    for index,((a,af),(b,bf)) in enumerate(zip(m.frames(nearest),m.frames(candidate))):
        flag=intensity(candidate,index)
        fallback=af&bf&(flag==-1)
        interpolated=af&bf&(flag==1)
        before=np.linalg.norm(a.astype(float),axis=-1)
        after=np.linalg.norm(b.astype(float),axis=-1)
        common=known&af&bf
        with np.errstate(invalid='ignore'):
            delta=np.abs(after-truth)-np.abs(before-truth)
            world=b.astype(float)@rotation.T+pose[:3]
        roi=known&bf&(np.abs(world[...,:2]-center)<.1).all(axis=-1)
        heights=np.abs(world[...,2][roi]-floor)
        interior_errors=np.abs(after[interior&bf]-truth[interior&bf])
        regression=np.argwhere(common&(delta>.00002))
        row=dict(case=case,frame=index+1,mask_equal=bool(np.array_equal(af,bf)),
            fallback_samples=int(fallback.sum()),fallback_xyz_exact=bool(np.array_equal(a[fallback],b[fallback])),
            interpolated_samples=int(interpolated.sum()),
            plane_ROI_max_m=float(heights.max()) if case.endswith('plane') and len(heights) else None,
            interior_samples=len(interior_errors),
            interior_max_range_error_m=float(interior_errors.max()) if len(interior_errors) else None,
            error_increase_max_m=float(delta[common].max()),regressions=len(regression),
            regression_keys=regression.tolist())
        row['boundary_pass']=row['mask_equal'] and row['fallback_samples']>0 and row['fallback_xyz_exact']
        row['range_regression_pass']=not len(regression)
        rows.append(row)
result=dict(boundary_pass=all(r['boundary_pass'] for r in rows),
    range_regression_pass=all(r['range_regression_pass'] for r in rows),
    controls=rows,scored_units=0,
    scope='same optical calibration; older different-calibration failures retained')
(ROOT/'projection_ab01/verdict.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({**result,'controls':[r for r in rows if r['frame']==2]}))
raise SystemExit(0 if result['boundary_pass'] and result['range_regression_pass'] else 1)
