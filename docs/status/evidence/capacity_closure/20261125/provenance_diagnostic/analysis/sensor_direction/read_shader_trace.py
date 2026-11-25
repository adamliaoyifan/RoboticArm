"""Join diagnostic intensity markers to immutable native ranges."""
import base64
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent
path=ROOT.parent.parents[1]/'g3_failure_review/qualify_native_patch_g7.py'
spec=importlib.util.spec_from_file_location('loader',path)
loader=importlib.util.module_from_spec(spec);spec.loader.exec_module(loader)
rows=[]
for label in ('plane','old_plane'):
    folder=ROOT/'shader_trace01'/label
    data=loader.load(folder)
    previous=loader.load(ROOT/'native01'/('combined_'+label))
    cloud=json.loads((folder/'cloud.json').read_text())
    field=next(x for x in cloud['field'] if x['name']=='intensity')
    intensity=np.ndarray((32,360),dtype='<f4',
        buffer=base64.b64decode(cloud['data']),offset=field['offset'],
        strides=(cloud['rowStep'],cloud['pointStep']))
    valid=data['finite']&previous['finite']
    error=np.max(np.linalg.norm(data['xyz'][valid]-previous['xyz'][valid],axis=1))
    assert np.array_equal(data['finite'],previous['finite']) and error<=.00002
    keys=[(9,109),(9,250),(11,109)] if label=='plane' else [(13,93),(12,87),(25,115)]
    rows.append(dict(case=label,xyz_delta_max_m=float(error),
        branch_counts={str(k):int((valid&(intensity==k)).sum()) for k in (-1,1)},
        probes=[dict(row=y,column=x,branch=float(intensity[y,x]),
                     xyz=data['world'][y,x].tolist()) for y,x in keys]))
(ROOT/'shader_trace01/verdict.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps(rows,indent=2))
