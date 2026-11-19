"""Measured g3 box2 admission replay and progressive-grid probe; no motion claim."""
import hashlib
import json
from pathlib import Path
import runpy
import time

runpy.run_path('scripts/production/test_source.py')
from luggage_planning.joint_operation.admission_replay import read_object, replay_record
from luggage_planning.joint_operation.placement_coverage import progressive_placements
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from luggage_description.payload_geometry.attachment_geometry import AttachmentGeometry
from luggage_description.payload_geometry.payload_envelope import PayloadEnvelope, EnvelopeLimits
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission

out = Path(__file__).parent
source = out.parent.parent / 'packing_search_coverage/20261119/evaluation/claude_eval/original3'
store = source / 'runtime/prepare/admission/ae7e23bd090265f6dcffc4758bc3cfcbd6ddd824feac254bd430a28510105a50'
trace_path = source / 'driver/prepare_trace_observed-1795093169831854334.json'
trace = json.loads(trace_path.read_text())
accounting = next(e[1] for e in trace if e[0]=='candidate_accounting')
bindings = [json.loads(line) for line in (store/'branches.jsonl').read_text().splitlines()]
bindings = [b for b in bindings if b['branch_id'] is not None]
snapshots = {}
parity = []
for binding in bindings:
    record = read_object(store, binding['replay_sha256'])
    identity = record['snapshot_sha256']
    if identity not in snapshots:
        snapshots[identity] = read_object(store, identity)
    result = replay_record(record, snapshots[identity])
    assert result['status']=='pass', result
    parity.append(dict(branch=binding['branch_id'], replay_sha256=binding['replay_sha256'], **result))

probes = []
for region, binding in enumerate(bindings[:3]):
    record = read_object(store, binding['replay_sha256'])
    data = record['inputs']
    snapshot = snapshots[record['snapshot_sha256']]
    raw = dict(data['attachment'])
    expected = raw.pop('digest')
    envelope = dict(raw.pop('conservative'))
    envelope['limits'] = EnvelopeLimits(**envelope['limits'])
    for name in ('dimensions_wdh','t_tcp_box_translation','t_tcp_box_quaternion_xyzw'):
        envelope[name] = tuple(envelope[name])
    geometry = AttachmentGeometry(**raw, conservative=PayloadEnvelope(**envelope))
    assert geometry.digest() == expected
    gate = SelectedPoseAdmission(snapshot['surface'], geometry.measured_dimensions_wdh,
        volume_verifier=KnownFreeVolume(snapshot['volume']), params=data['solver_params'],
        geometry=placement_geometry(geometry), release_gap_m=data['release_gap_m'],
        obstacle_margin_xyz=data['obstacle_margin_xyz'])
    rows = [PlacementCandidate(name,Transform(tuple(p['position']),tuple(p['orientation'])))
            for name,p in accounting['positions'].items()
            if name.startswith('c') and p['region']==region and p['layer']=='floor']
    began = time.perf_counter()
    ordered = list(progressive_placements(rows))
    order_s = time.perf_counter()-began
    checked = []
    for placement in ordered[:128]:
        pose = placement.container_from_box
        verdict = gate.pose_verdict(pose.translation, pose.quaternion_xyzw)
        checked.append(dict(slot=placement.slot_id, position=pose.translation,
                            accepted=verdict['accepted'],reason=verdict['reason']))
        if verdict['accepted']:
            break
    probes.append(dict(region=region, geometry_sha256=geometry.digest(),
        snapshot_sha256=record['snapshot_sha256'], existing_pose_count=len(rows),
        order_s=order_s, checked=checked, admitted=any(p['accepted'] for p in checked)))
report = dict(scope='exact g3 admission parity plus current-map progressive existing-pose probe',
    trace_sha256=hashlib.sha256(trace_path.read_bytes()).hexdigest(), parity=parity,
    probes=probes, native_motion='not_evaluated',
    limits='No native IK/path replay, no full preparation replay, no GEN6 target substitution or capacity claim.')
(out/'replay_g3.json').write_text(json.dumps(report,indent=2)+'\n')
print('admission parity',len(parity),'/',len(bindings))
for p in probes:
    print('region',p['region'],'poses',p['existing_pose_count'],'checks',len(p['checked']),
          'admitted',p['admitted'],'order_s',round(p['order_s'],4))
