"""Audit finite balanced-view results; no new request, ray or pose calculation."""
import hashlib
import json
from pathlib import Path
R=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
f=json.loads((R/'native_freeze.json').read_text())
m=json.loads((R/'camera_origins.json').read_text())
s=json.loads((R/'coupled_views.json').read_text())
n=json.loads((R/'native_balanced01/manifest.json').read_text())
q=json.loads((R/'broad_phase_qualification.json').read_text())
assert f['sha256']==sha(R/'camera_origins.json') and f['coupled_sha256']==sha(R/'coupled_views.json')
assert m['complete'] and m['pure_refinements']==4 and len(m['cells'])==5
assert s['complete'] and len(s['cells'])==5 and len(q)==5 and all(x['mask_parity'] for x in q)
assert n['complete'] and n['controls_qualified'] and n['child_exit']==0
assert [x['case'] for x in n['calls']]==f['native_candidate_order']
assert len(n['calls'])==2 and all(x['success'] and x['complete'] for x in n['calls'])
for x in n['calls']:
    for kind in ['request','response']:
        assert sha(R/'native_balanced01'/(x['case']+'_'+kind+'.cdr'))==x[kind+'_sha256']
summary=dict(task_execution='complete',finite_balanced_improvement='found_and_native_guarded',
    pure_refinements=4,native_requests=2,physical_actions=0,map_updates=0,admission_calls=0,
    runtime_changed=False,live_coverage='not_evaluated',full_goal_complete=False,
    interpretation='Count improvement, not set dominance or detection/free/capacity proof',
    before_runtime='Qualify portal passage and actual-input ownership; keep final native authority.')
(R/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
lines=['# Balanced aim: finite two-sensor improvements with guarded routes','',
       'Generation7 completes the final frozen pose matrix without expanding it.',
       'Four new refinements each ran once; all converged under actual limits/FK checks.',
       'No runtime edit, simulator, physical motion, map update or score. Original deadline unchanged.',
       '', '## Frozen comparison', '',
       'The same240-floor/4350-volume/453-witness domains, actual pre-view map and',
       'measured seed/model/CameraInfo were used. All five pose/mesh prefilter controls',
       'completed before the larger-domain sensor phase. Optical/LiDAR use separate',
       'origins/axes and current source-bound geometry; union masks are pointwise.', '',
       '| Intent | Potentially visible unknown floor /228 | Unknown volume /4152 | Unknown volume gained/lost | Native |',
       '|---|---:|---:|---:|---|']
for c in f['comparisons']:
    native=next((x for x in n['calls'] if x['case']==c['case']),None)
    status=native['reason'] if native else ('reference' if c['case']=='baseline' else 'not_requested:paired_gate')
    lines.append(f"|{c['case']}|{c['floor']['potential']}|{c['volume']['potential']}|{c['volume']['gained']}/{c['volume']['lost']}|{status}|")
lines += ['', 'The paired gate was frozen before native requests (>124 floor and>=3417 volume).',
          'The453 historical witness does not rank intents. Native winner requests ran once',
          'each with the original private full scene and whole-interior unknown guard;',
          'both direct sampled paths were complete,199/201 checked states,0.333/0.019s.',
          'Stable code/model/parameters/actual request scene identity matches qualified',
          'positive/collision controls. The owned native child stopped, exit0.', '',
          'The best candidate gains60 and loses4 unknown floor targets, gains626 and',
          'loses196 unknown volume targets. Improving counts do not imply set inclusion.',
          'No prediction clears unknown or supplies physical detection/whole-plan evidence.', '',
          '## Engineering implication and remaining model qualification', '',
          'Reducing standoff while retaining a less downward aim can address foreground',
          'occlusion without the large upper-volume losses of the first partial matrix.',
          'This is an input-derived camera intent, not permission to copy a historical',
          'joint vector into code. Final native IK may choose a different branch; actual',
          'measured map and motion admission remain authoritative.', '',
          'The retained visibility adapter explicitly models own meshes and two furniture',
          'boxes. It does not yet clip each sensor ray through the calibrated aperture.',
          'Before runtime adoption, qualify that portal constraint: a projected target',
          'inside FOV may still be behind an opening frame or side wall. Apply the check',
          'to each actual sensor origin, preserve existing masks and exact losses, and',
          'reuse these poses/routes rather than expand the pose search. The current',
          'counts remain scoped to their declared occluder model; do not relabel them',
          'physical visibility or silently retain them as qualified portal-aware gains.', '',
          'A supported runtime policy must respect actual integrated sensor selection:',
          'the balanced improvement uses LiDAR and cannot be assumed for RGB-D alone.',
          'Use calibrated scene, actual CameraInfo, immutable measured joints, available',
          'pre-view map and public priors; keep CPU/IK budget and failures explicit.',
          'Avoid unused caches, hidden driver state, more actions or safety relaxation.',
          'Independent floor metrology, actual observation gain, prepare/connection,',
          'full cycle, original3 and mixed capacity remain open.']
(R/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(summary))
