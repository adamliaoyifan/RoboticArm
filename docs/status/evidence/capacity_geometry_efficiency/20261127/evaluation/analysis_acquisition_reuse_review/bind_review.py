"""Bind read-only review sources and existing seed1 summaries; no service calls."""
import hashlib
import json
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parent
workspace = Path('/tmp/elfin-capacity-geometry-20261127')
terminal = root.parent / 'analysis_seed1_terminal'
expected = {'result.json':'ffd202da61c53fd2fa08b44bb71f5aefe913f55da37bd2a83fb741f17d81a9b5',
            'supplement.json':'1e44855352202c5e1c8a2d43d64931abed6529ee7ca4899aeea26741e6618eb7'}
sources = {}
def read(path):
    data = path.read_bytes()
    sources[str(path)] = hashlib.sha256(data).hexdigest()
    return data

documents = {}
for name, sha in expected.items():
    path = terminal / name
    documents[name] = json.loads(read(path))
    assert sources[str(path)] == sha
recovery = documents['result.json']['recovery']
acquisitions = documents['supplement.json']['acquisitions']
summary = {'recovery':{key:recovery[key] for key in (
    'request_count','reason_counts','unique_task_domain_count','unique_query_ids',
    'unique_physical_probe_signatures','all_zero_dispatch','retained_acquisition_union',
    'assessment_reason_counts')},
    'acquisitions':{key:acquisitions[key] for key in (
        'requests','unique_raw_sha256','all_unique_decoded_responses_field_equal',
        'evidence_sha256','unique_depth_data_hashes','unique_mask_data_hashes',
        'unique_rgb_data_hashes','interpretation')},
    'scope':'Bound existing summary values; raw payload equivalence was independently measured by seed1 terminal owner',
    'inputs':dict(sources)}
with (root/'workload_summary.json').open('x') as stream:
    json.dump(summary,stream,indent=2,sort_keys=True);stream.write('\n')

controls = [
 ('C01','validated miss then hit','One image RPC, later light acquire checks; identical view and independent probe assessments'),
 ('C02','camera stripped before initial current','Quality retained but camera false refuses despite cached bytes'),
 ('C03','camera stripped after retain before acquire','Naive historical-true design false-succeeds; fresh acquire Retain refuses'),
 ('C04','camera stripped after acquire before publication','Next required current/check refuses; no issued plan'),
 ('C05','producer TTL/revoke/policy change','Current binding/camera fails; cache cannot revive or renew'),
 ('C06','local TTL/forget/replacement during miss or hit','Exact context identity check fails; no cache/Entry resurrection'),
 ('C07','wrong wire identity/digest or timeout on miss','Refuse with no success/negative cache'),
 ('C08','same contact under other task/domain/generation','No acquisition reuse across owner bindings'),
 ('C09','byte/count limits and issued shared view','Original max_bytes enforced; optional cache miss fallback; no TTL/order renewal'),
 ('C10','moved/stale joints and map/static scene change','Original live-source guards still refuse'),
 ('C11','independent check after issued plan loses camera','check does fresh acquire validation and refuses old cached/issued view'),
 ('C12','post-motion continuation','Fetch new unbound acquisition and run association; never return old cache'),
 ('C13','deadline/cancel/trace','No late success or synthetic RPC; hit carries original evidence and fresh check identity'),
]
with (root/'required_controls.json').open('x') as stream:
    json.dump({'status':'not_evaluated','reason':'Consumer cache was not implemented',
               'controls':[{'id':key,'trigger':trigger,'expected':value} for key,trigger,value in controls]},
              stream,indent=2,sort_keys=True);stream.write('\n')

for relative in (
 'src/luggage_planning/luggage_planning/joint_operation/view_owner.py',
 'src/luggage_planning/luggage_planning/joint_operation/view_context.py',
 'src/luggage_planning/luggage_planning/joint_operation/actual_contact.py',
 'src/luggage_planning/luggage_planning/joint_operation/prepare_node.py',
 'src/luggage_planning/luggage_planning/joint_operation/view_reprepare.py',
 'src/luggage_planning/luggage_planning/joint_operation/view_execution_ports.py',
 'src/luggage_planning/luggage_planning/joint_operation/pickup_observation.py',
 'src/luggage_planning/test/test_pickup_view_context.py',
 'src/luggage_planning/test/test_pickup_view_owner.py',
 'src/luggage_msgs/srv/RetainSuctionObservationV2.srv',
 'src/luggage_perception/luggage_perception/frozen_suction_service.py',
 'src/luggage_perception/luggage_perception/frozen_suction_observation.py',
 'src/luggage_perception/luggage_perception/pickup_view_evidence.py',
 'src/luggage_perception/luggage_perception/pickup_view_service.py',
 'src/luggage_perception/luggage_perception/pickup_view_association.py'):
    read(workspace/relative)
read(Path(__file__).resolve())
head = subprocess.check_output(['git','-C',str(workspace),'rev-parse','HEAD'],text=True).strip()
dirty = subprocess.check_output(['git','-C',str(workspace),'status','--porcelain','--untracked-files=no'],text=True).strip()
assert head == '6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd' and not dirty
with (root/'source_manifest.json').open('x') as stream:
    json.dump({'frozen_revision':head,'tracked_dirty':dirty,'inputs':sources,
               'scope':'Read-only source review and eight producer controls; consumer/performance not_evaluated'},
              stream,indent=2,sort_keys=True);stream.write('\n')
print(json.dumps({'source_count':len(sources),'frozen_revision':head,'tracked_dirty':dirty,
                  'acquisition_requests':acquisitions['requests'],
                  'retrieval_rpc_union_s':recovery['retained_acquisition_union']['union_s'],
                  'required_consumer_controls':len(controls)},sort_keys=True))
