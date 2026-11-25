"""Analytic native plane/box truth and unchanged no-return controls."""
import importlib.util,json
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parent
old=r.parents[1]/'g3_failure_review'
def module(name,path):
 spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
loader=module('plane_loader',old/'qualify_native_patch_g7.py')
box_math=module('box_math',old/'lidar_plane_controls/analyze.py')
plan=json.loads((r/'native_plane/plan.json').read_text())
centers={'plane':np.array(plan['source']['container_xyz'][:2]),'old_plane':np.array([.385,-.215])}
rows=[]
def gate(name,passed,**values):rows.append(dict(name=name,passed=bool(passed),**values))
for label in ('plane','old_plane'):
 base_folder=r/'native_plane/plane' if label=='plane' else old/'native_g7/patched_plane'
 a=loader.load(base_folder);b=loader.load(r/'sensor_direction/native01'/('combined_'+label))
 finite=a['finite']&b['finite'];roi=finite&(np.abs(b['world'][...,:2]-centers[label])<.1).all(axis=-1)
 errors=np.abs(b['world'][...,2][roi]-b['floor'])
 gate(label+'_planar_accuracy',len(errors)>0 and errors.max()<=.00002,samples=len(errors),max_height_error_m=float(errors.max()),limit_m=.00002)
 gate(label+'_no_return_mask',np.array_equal(a['finite'],b['finite']))
 seam=abs(b['ranges'][:,0]-b['ranges'][:,-1]);valid=b['finite'][:,0]&b['finite'][:,-1]
 gate(label+'_seam',valid.any() and seam[valid].max()<=.002,max_m=float(seam[valid].max()))
 raised_label='raised' if label=='plane' else 'old_raised'
 base_raise=r/'native_plane/raised' if label=='plane' else old/'native_g7/patched_raised'
 a=loader.load(base_raise);b=loader.load(r/'sensor_direction/native01'/('combined_'+raised_label))
 half=.1 if label=='plane' else .15
 lower=np.array([*(centers[label]-half),b['floor']]);upper=np.array([*(centers[label]+half),b['floor']+.03])
 errors_by=[]
 for data in (a,b):
  with np.errstate(invalid='ignore',divide='ignore'):
   directions=(data['world']-data['origin'])/data['ranges'][...,None]
   floor_range=(data['floor']-data['origin'][2])/directions[...,2]
  floor_range=np.where(floor_range>0,floor_range,np.inf)
  hit=box_math.first_box(data['origin'],directions.reshape(-1,3),lower,upper).reshape(32,360)
  expected=np.minimum(hit,floor_range)
  known=data['finite']&np.isfinite(expected)&(expected>0)
  obstacle=known&(hit<floor_range)
  error=np.abs(data['ranges']-expected)
  expected_xyz=data['origin']+directions*expected[...,None]
  interior=obstacle&(np.abs(expected_xyz[...,2]-upper[2])<1e-8)&(np.abs(expected_xyz[...,:2]-centers[label])<half*.5).all(axis=-1)
  errors_by.append((error,known,obstacle,interior))
 before,after=errors_by
 rows.append(dict(name=raised_label+'_whole_obstacle_measurement',passed=True,measurement_only=True,samples=int(after[2].sum()),max_range_error_m=float(after[0][after[2]].max())))
 obstacle=after[3];gate(raised_label+'_obstacle_interior',obstacle.any() and after[0][obstacle].max()<=.001,
  samples=int(obstacle.sum()),max_range_error_m=float(after[0][obstacle].max()) if obstacle.any() else None,limit_m=.001,status='measured' if obstacle.any() else 'not_evaluated')
 known=before[1]&after[1];delta=after[0][known]-before[0][known]
 gate(raised_label+'_no_accuracy_regression',delta.size>0 and delta.max()<=.00002,
  compared=delta.size,max_error_increase_m=float(delta.max()),limit_m=.00002)
 gate(raised_label+'_no_return_mask',np.array_equal(a['finite'],b['finite']))
result=dict(passed=all(x['passed'] for x in rows),controls=rows,scored_units=0,product_adoption='not_authorized_by_this_result')
(r/'sensor_direction/native01/combined_verdict.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result));raise SystemExit(0 if result['passed'] else 1)
