"""Verify geometry and conditional results without replaying any lease again."""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_planning.joint_operation.admission_replay import read_object

R=Path(__file__).resolve().parent
P=R.parent/'coupled_view_followup'
RUN=Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
STORE=RUN/'runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0'
data=json.loads((R/'preview_gain.json').read_text())
domains=json.loads((P/'domains.json').read_text())
views=json.loads((P/'coupled_views.json').read_text())
later=read_object(STORE,domains['snapshot'])
assert data['complete'] and views['complete']
for field in ['epoch','geometry_hash','config_digest','clock_domain']:
    assert str(data['source'][field])==str(later['map_source'][field]),field
assert data['source']['observed_revision']<later['map_source']['observed_revision']
v=later['volume']
assert data['geometry']['dimensions']==[v['nx'],v['ny'],v['nz']]
np.testing.assert_allclose(data['geometry']['origin_container'],[*v['origin_xy'],v['floor_z']],atol=0,rtol=0)
assert data['geometry']['resolution_m']==v['resolution']
launch=json.loads((RUN/'runtime/launch.json').read_text())
scene=load_scene_tf_config(launch['resolved']['scene_tf_config'])
translation,rpy=world_transform(scene,'container_link')
axes=Rotation.from_euler('xyz',rpy)
for name,keys in domains['keys'].items():
    points=np.array(data['geometry']['origin_container'])+(np.array(keys)+.5)*data['geometry']['resolution_m']
    expected=axes.apply(points)+translation
    np.testing.assert_allclose(expected,domains['world_targets'][name],atol=1e-9,rtol=0)
    assert keys==data['domains'][name]['keys']
    unknown=np.array(data['domains'][name]['unknown_mask'],dtype=bool)
    baseline=np.array(views['cells'][0]['domains'][name]['union_mask'],dtype=bool)
    for row,view in zip(data['cells'],views['cells']):
        assert row['case']==view['case']
        mask=np.array(view['domains'][name]['union_mask'],dtype=bool)
        actual=row['domains'][name]
        assert actual['unknown_denominator']==int(unknown.sum())
        assert actual['potentially_visible_unknown']==int((mask&unknown).sum())
        assert actual['gained_unknown']==int((mask&~baseline&unknown).sum())
        assert actual['lost_unknown']==int((~mask&baseline&unknown).sum())
for path,digest in data['inputs'].items():
    assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest,path
assert [c['status'] for c in data['controls']]==['captured','rejected','rejected']
assert [c.get('reason') for c in data['controls']]==[None,'OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH',
                                                  'OBSERVER_PAGE_PROGRESS_OR_COMPLETENESS']
assert all(len(c['releases'])==1 for c in data['controls'])
summary=dict(task_execution='complete',archived_consumer_replay='pass',
    input_layer='real archived pre-view native lease, public capture consumer, no I/O transport',
    controls='one healthy, named identity and truncation refusals',geometry_and_mask_audit='pass',
    map_writes=0,native_calls=0,ik_refinements=0,physical_actions=0,scored_cases=0,
    current_policy='retain default pending balanced/task-relevant intent evidence',
    finite_conclusion='Existing pre-view known cells do not remove the upper-volume prediction losses.',
    runtime_snapshot_reuse='available but not implemented without a supported consumer',
    full_goal_complete=False)
(R/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
lines=['# Actual pre-view map: the floor/upper-space tradeoff remains',
       '', 'Generation6 preserves the original eight-hour deadline. No runtime change, new pose,',
       'refinement, native request, map update, simulator, action or score.', '',
       '## Replayed input and controls', '',
       'The actual public ObserverSnapshotPort.capture consumed the exact archived initialization',
       'lease/pages through a no-I/O transport. Every request field matched its archived',
       'counterpart; every input byte matched driver/manifest.json. The healthy capture',
       'completed all11 reads. Independent identity and truncated-page controls refused',
       'with their named production errors; all three released their lease exactly once.',
       'This replays the consumer; it neither reintegrates sensors nor reconstructs old',
       'server state beyond the recorded pages. Evidence provenance has no declared-free.',
       '',f"Source epoch{data['source']['epoch']}, map revision{data['source']['map_revision']}, observed revision{data['source']['observed_revision']},",
       f"last acquisition{data['source']['last_integrated_stamp_ns']}ns. Full active volume:",
       f"{data['full_volume_counts']['unknown']} unknown,{data['full_volume_counts']['free']} free,{data['full_volume_counts']['occupied']} occupied.",
       'These pages precede startup CameraInfo/IK/action records by the original monotonic',
       'record order. Geometry/config/epoch match the later diagnostic snapshot, while',
       'map and observed versions remain distinct. Exact key/world-coordinate audit passes.',
       '', '## Visibility conditioned on this actual input', '',
       '| Intent | Potentially visible unknown floor /228 | Potentially visible unknown volume /4152 | Unknown volume gained /lost vs baseline |',
       '|---|---:|---:|---:|']
for c in data['cells']:
    a,b=c['domains']['floor'],c['domains']['volume']
    lines.append(f"|{c['case']}|{a['potentially_visible_unknown']}|{b['potentially_visible_unknown']}|{b['gained_unknown']}/{b['lost_unknown']}|")
lines += ['', 'The denominator difference matters:240/4350 are full sparse domains, whereas',
          '228/4152 are their actual pre-view unknown subsets.12 floor and198 volume targets',
          'already free remain retained evidence; a new viewpoint does not erase them.',
          'The453-witness was entirely unknown before the move and is diagnostic only.',
          'A predicted visible unknown remains unknown until actual sensor integration.',
          'No count here certifies free volume, support, a route, prepare or capacity.', '',
          '## Engineering decision', '',
          'The partial horizontal-plus intent gains70 currently unknown floor targets but',
          'loses1670 still-unknown volume targets that the baseline model could see. Only',
          'a small fraction was already known, so previous evidence does not eliminate',
          'the coupled-sensor tradeoff. Do not quietly replace the default based solely',
          'on a historical release witness or floor count. A balanced view comparison or',
          'a task-relevant current-box demand is needed to justify the next policy.', '',
          'The present driver already performs the full pre-view acquisition but discards',
          'the returned snapshot in begin_initialization. That is an available future input,',
          'not a reason to add an unused cache or another map RPC. If a supported selector',
          'is implemented, pass an explicit initialization context to its owner rather than',
          'adding hidden mutable driver state. During BUILDING there is no captured context;',
          'that case needs an explicit bounded default, never invented free space.', '',
          'Current-box measurement occurs later in this driver, so no startup policy may',
          'pretend to know current/future box dimensions. Any sequencing change must bind',
          'its perception, spawn/real-pickup ownership and new collision scene before tests.',
          'Keep current margins/support/release/unknown semantics. Independent floor-source',
          'metrology and the live prepare/connection/full-cycle/capacity gates remain open.']
(R/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(summary))
