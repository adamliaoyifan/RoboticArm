"""Qualify startup-only canvas repair without dropping the first frame."""
import base64
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent

def frames(folder):
    manifest=json.loads((folder/'manifest.json').read_text())
    assert manifest['renderer_identity_captured'] and manifest['sensor_identity_captured']
    assert not manifest['residuals_after']
    result=[]
    for record in manifest['frame_files']:
        raw=(folder/record['path']).read_bytes()
        assert hashlib.sha256(raw).hexdigest()==record['sha256']
        cloud=json.loads(raw); fields={f['name']:f for f in cloud['field']}
        xyz=np.stack([np.ndarray((cloud['height'],cloud['width']),dtype='<f4',
            buffer=base64.b64decode(cloud['data']),offset=fields[k].get('offset',0),
            strides=(cloud['rowStep'],cloud['pointStep'])) for k in ('x','y','z')],axis=-1)
        result.append((xyz,np.isfinite(xyz).all(axis=-1)))
    return result

def compare(a,b):
    valid=a[1]&b[1]
    error=float(np.linalg.norm(a[0][valid].astype(float)-b[0][valid].astype(float),axis=-1).max())
    same_mask=bool(np.array_equal(a[1],b[1]))
    return dict(passed=same_mask and error<=.00002,finite_mask_equal=same_mask,
                xyz_difference_max_m=error,common_samples=int(valid.sum()))

if __name__=='__main__':
    rows=[]
    for label in ('plane','old_plane'):
        before=frames(ROOT/'frame_sequence01'/('original_'+label))
        after=frames(ROOT/'canvas_installed01'/label)
        assert len(before)==len(after)==3
        for name,a,b in [('first_vs_second',after[0],after[1]),
                         ('second_vs_third',after[1],after[2]),
                         ('steady_vs_baseline',after[1],before[1])]:
            rows.append(dict(case=label,control=name,**compare(a,b)))
        baseline=compare(before[0],before[1])
        rows.append(dict(case=label,control='negative_original_first_differs',
                         passed=not baseline['passed'],observation=baseline))
    result=dict(passed=all(r['passed'] for r in rows),controls=rows,scored_units=0,
        scope='startup canvas; steady plane accuracy remains unresolved')
    (ROOT/'canvas_installed01/verdict.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    raise SystemExit(0 if result['passed'] else 1)
