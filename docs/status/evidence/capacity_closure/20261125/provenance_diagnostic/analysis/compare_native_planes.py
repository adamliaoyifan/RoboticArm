"""Compare the frozen two-control sensor outputs, no threshold changes."""
import importlib.util,json
from pathlib import Path
import numpy as np
r=Path(__file__).resolve().parent
source=r.parents[1]/'g3_failure_review/qualify_native_patch_g7.py'
spec=importlib.util.spec_from_file_location('qualified_plane_loader',source);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
p=json.loads((r/'native_plane/plan.json').read_text());sample=p['source'];index=p['sample_index']
plane=m.load(r/'native_plane/plane');raised=m.load(r/'native_plane/raised')
# Source index addresses the compacted mask output, not the raw scan.
# Bind direction before comparing range or any floor outcome.
unit=np.asarray(sample['source_xyz']);unit=unit/np.linalg.norm(unit)
raw=plane['xyz'].reshape(-1,3);norms=np.linalg.norm(raw,axis=1)
with np.errstate(invalid='ignore',divide='ignore'): differences=np.linalg.norm(raw/norms[:,None]-unit,axis=1)
finite=np.flatnonzero(np.isfinite(differences));ordered=finite[np.argsort(differences[finite])]
index=int(ordered[0]);direction_error=float(differences[index])
assert direction_error<1e-6 and differences[ordered[1]]>1e-3
xyz=plane['world'].reshape(-1,3)[index];source_xyz=raw[index]
live=np.array(sample['source_xyz']);target=np.array(sample['container_xyz'])
roi=(np.abs(plane['world'][...,:2]-target[:2])<.1).all(axis=-1)&plane['finite']
error=plane['world'][...,2][roi]-plane['floor']
rpoint=raised['world'].reshape(-1,3)[index]
result=dict(compacted_source_index=p['sample_index'],native_scan_index=index,direction_error=direction_error,controls_native_identity=all(x['manifest']['renderer_identity_captured'] for x in (plane,raised)),
 no_residuals=all(x['manifest']['residuals_after']==[] for x in (plane,raised)),
 plane_sample=xyz.tolist(),live_sample=target.tolist(),
 native_vs_live_source_error_m=float(np.linalg.norm(source_xyz-live)),
 native_vs_live_world_error_m=float(np.linalg.norm(xyz-target)),
 sample_above_plane_m=float(xyz[2]-plane['floor']),sample_above_configured_floor_m=float(xyz[2]-.53),
 matched_at_frozen_20um_bound=bool(np.linalg.norm(source_xyz-live)<=.00002),
 roi_samples=int(roi.sum()),roi_plane_error_range_m=[float(error.min()),float(error.max())],
 raised_sample=rpoint.tolist(),raised_height_m=float(rpoint[2]-plane['floor']),
 raised_distinguishable=bool(rpoint[2]-plane['floor']>.02),
 scope='same-pose static plane sensor control; not historical clock-generation six-cell causal proof')
(r/'native_plane/comparison02.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
assert result['controls_native_identity'] and result['no_residuals']
# These comparison verdicts are preserved even when false; no test-to-green.
