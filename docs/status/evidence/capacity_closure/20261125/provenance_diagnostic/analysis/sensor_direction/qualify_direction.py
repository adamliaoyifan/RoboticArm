import importlib.util,json
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parent;a=r.parent
p=a.parents[1]/'g3_failure_review/qualify_native_patch_g7.py'
spec=importlib.util.spec_from_file_location('loader',p);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
stock=m.load(a/'native_plane/plane')
rows=[]
for name in ('rebuilt_original','indexed_original','combined_plane','combined_raised','combined_old_plane','combined_old_raised'):
 d=m.load(r/'native01'/name);xyz=d['xyz'];finite=d['finite']
 h=np.linspace(-3.14159265,3.14159265,360);v=np.linspace(-.12217305,.90757121,32)
 dh=(np.arctan2(xyz[...,1],xyz[...,0])-h+np.pi)%(2*np.pi)-np.pi
 dv=np.arctan2(xyz[...,2],np.hypot(xyz[...,0],xyz[...,1]))-v[:,None]
 h_error=float(np.abs(dh[finite]).max());v_error=float(np.abs(dv[finite]).max())
 row=dict(name=name,h_error_max_rad=h_error,v_error_max_rad=v_error,samples=int(finite.sum()),
  sensor_identity=d['manifest']['sensor_identity_captured'],renderer_identity=d['manifest']['renderer_identity_captured'])
 if name=='rebuilt_original':
  common=finite&stock['finite'];delta=float(np.linalg.norm(xyz[common]-stock['xyz'][common],axis=1).max())
  row.update(stock_max_xyz_difference_m=delta,finite_mask_equal=bool(np.array_equal(finite,stock['finite'])))
  row['passed']=row['finite_mask_equal'] and delta<=.00002
 else:row['passed']=h_error<=2e-7 and v_error<=2e-7
 assert row['sensor_identity'] and row['renderer_identity']
 rows.append(row)
result=dict(passed=all(r['passed'] for r in rows),controls=rows)
(r/'native01/direction_verdict.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
raise SystemExit(0 if result['passed'] else 1)
