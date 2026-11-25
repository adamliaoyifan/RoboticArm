"""Retain per-ray error regressions, including raster boundary failures."""
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('measurement',ROOT/'measure_projection_control.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
spec=importlib.util.spec_from_file_location('legacy',ROOT.parent.parents[1]/'g3_failure_review/qualify_native_patch_g7.py')
legacy=importlib.util.module_from_spec(spec);spec.loader.exec_module(legacy)
rows=[]
for name in ('plane','raised','old_plane','old_raised','aligned_raised'):
    folder=ROOT/'projection_control01'/name
    pose,rotation,floor,truth,known,interior,_,_=m.scene(folder)
    xyz,finite=m.frames(folder)[1]
    if name=='aligned_raised':
        baseline=m.frames(ROOT/'projection_control01/aligned_baseline')[1]
        before_xyz,before_finite=baseline
    elif name in ('plane','old_plane'):
        before_xyz,before_finite=m.frames(ROOT/'frame_sequence01'/('original_'+name))[1]
    else:
        path=ROOT.parent/'native_plane/raised' if name=='raised' else ROOT.parent.parents[1]/'g3_failure_review/native_g7/patched_raised'
        data=legacy.load(path)
        before_xyz,before_finite=data['xyz'],data['finite']
    before=np.linalg.norm(before_xyz.astype(float),axis=-1)
    after=np.linalg.norm(xyz.astype(float),axis=-1)
    common=known&finite&before_finite
    with np.errstate(invalid='ignore'):
        delta=np.abs(after-truth)-np.abs(before-truth)
    indexes=np.argwhere(common&(delta>.00002))
    rows.append(dict(case=name,compared=int(common.sum()),regressions=len(indexes),
        maximum_error_increase_m=float(delta[common].max()),passed=not len(indexes),
        finite_mask_equal=bool(np.array_equal(finite,before_finite)),
        new_false_finite=int((finite&~known&~before_finite).sum()),
        new_missed_expected=int((~finite&known&before_finite).sum()),
        rows=[dict(row=int(y),column=int(x),delta_m=float(delta[y,x]),
                  before_error_m=float(abs(before[y,x]-truth[y,x])),
                  after_error_m=float(abs(after[y,x]-truth[y,x])),
                  expected_range_m=float(truth[y,x]),
                  expected_endpoint=(pose[:3]+(xyz[y,x]@rotation.T/after[y,x])*truth[y,x]).tolist())
              for y,x in indexes]))
result=dict(passed=all(r['passed'] for r in rows),cases=rows,
            scope='finite expected first-hit range; old first-frame results retained')
(ROOT/'projection_control01/range_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({**result,'cases':[{k:v for k,v in r.items() if k!='rows'} for r in rows]}))
raise SystemExit(0 if result['passed'] else 1)
