"""Exact profile03 inputs; component-only binding comparison, no native work."""
import argparse
from dataclasses import asdict
import gzip
import hashlib
import json
from pathlib import Path
import statistics
import subprocess
import sys
import time
from types import SimpleNamespace

sys.path.insert(0, 'scripts/production')
from packing_diagnosis.evidence import boundary_rows, split_requests, boundary_message, reconstruct_map
from luggage_planning.joint_operation.admission_replay import read_object, replay_record
from luggage_planning.joint_operation.candidates import CandidateBindingContext, bind_candidate_geometry
from luggage_planning.joint_operation.contacts import contact_query, contact_evidence
from luggage_planning.placement_prior.snapshot import build_private_snapshot
from luggage_planning.placement_prior.contracts import Transform, PlacementCandidate
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from luggage_perception.ros_suction_domain import domain_from_message
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import PrepareJointOperationV2, CheckGraspLocalPaths, EvaluateFrozenSuctionV2
from moveit_msgs.srv import GetPlanningScene
import rclpy.serialization as serialization

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--case', type=Path, required=True)
parser.add_argument('--profile', type=Path, required=True)
parser.add_argument('--model', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
(args.output/'runner.py').write_bytes(Path(__file__).read_bytes())
profile = json.loads(args.profile.read_text())
rows = split_requests(boundary_rows(args.case))[profile['request_index']]
sources = []
def read(row, kind):
    sources.append(row)
    return boundary_message(args.case, row, kind)
def first(name, kind):
    return read(next(row for row in rows if row['boundary'] == name), kind)
request = first('prepare_request', PrepareJointOperationV2.Request)
response = first('prepare_response', PrepareJointOperationV2.Response)
assert request.request_id == profile['request_id']
trace = json.loads(response.trace_json)
ledger = next(row[1] for row in trace if isinstance(row,list) and row[0]=='candidate_accounting')
store = args.case/'runtime/prepare/admission'/hashlib.sha256(request.request_id.encode()).hexdigest()
record = read_object(store, profile['record_sha256'])
saved = read_object(store, profile['snapshot_sha256'])
assert replay_record(record,saved)['parity']
limits = EnvelopeLimits(**record['inputs']['attachment']['conservative']['limits'])
container = Transform(**saved['world_from_container'])
captured, _ = reconstruct_map(args.case, rows,
    SimpleNamespace(scene_revision=saved['confirmed_record']['scene_revision']), request)
assert captured.surface.record_json == saved['confirmed_record_json']
assert captured.surface.confirmation_json == saved['confirmation_json']
margin = record['inputs']['obstacle_margin_xyz']
local = first('local_request', CheckGraspLocalPaths.Request)
scene = first('scene_response', GetPlanningScene.Response).scene
domain = domain_from_message(first('domain_admission_input', SuctionTopDomainV2))
snapshot = build_private_snapshot(captured.surface, scene, local.model_sha256, container,
    collision_margin_m=margin[0], vertical_collision_margin_m=margin[2], volume=captured.volume)
assert len(snapshot.scene_cdr) == profile['private_scene_bytes']
assert profile['association_path'] == 'absent'
assert all(obj.id != profile['pickup_id'] for obj in scene.world.collision_objects)
model = load_suction_contact_model(str(args.model))
assert model.identity_hash == domain.contact_model_hash
contact = None
frozen = None
for row in rows:
    if row['boundary'] == 'quality_frozen_request':
        frozen = read(row, EvaluateFrozenSuctionV2.Request)
    elif row['boundary'] == 'quality_frozen_response' and frozen is not None:
        returned = read(row, EvaluateFrozenSuctionV2.Response)
        query = contact_query(domain, frozen.detection, frozen.queries, model,
            budget_s=frozen.budget_s, max_refinements=frozen.max_refinements,
            expected_policy_sha256=frozen.binding.quality_policy_sha256)
        evidence = contact_evidence(returned,query,domain,model)
        for candidate in evidence.contacts:
            box_from_contact = Transform(domain.box_xyz_world,domain.box_quaternion_xyzw).inverse().compose(candidate.world_from_contact)
            tool_box = box_from_contact.inverse()
            geometry = freeze_geometry(domain.box_wdh, tool_box.translation, tool_box.quaternion_xyzw, limits)
            if geometry.digest() == record['inputs']['attachment']['digest']:
                contact = candidate
                break
        if contact is not None:
            break
assert contact is not None, 'no archived contact matches the profile03 attachment identity'
slots = tuple(PlacementCandidate(key, Transform(value['position'],value['orientation']))
    for key,value in ledger['positions'].items() if not key.startswith('frontier-') and value['layer']=='floor')[:8]
assert len(slots) == 8
original = (snapshot.scene_cdr, snapshot.surface_cdr, snapshot.identity, domain.digest())
meta = asdict(snapshot)
for name in ('scene_cdr','surface_cdr'):
    (args.output/(name+'.gz')).write_bytes(gzip.compress(meta.pop(name)))
metadata = dict(snapshot=meta, domain={**asdict(domain),'support':domain.support.hex()},
    limits=asdict(limits), contact=asdict(contact), slots=[asdict(slot) for slot in slots],
    observation_id=request.observation_id, pickup_object_id=profile['pickup_id'], sources=sources)
(args.output/'inputs.json').write_text(json.dumps(metadata,indent=2)+'\n')
(args.output/'model.yaml').write_bytes(args.model.read_bytes())
results = []
expected = None
real_decode = serialization.deserialize_message
for repetition in range(3):
    for cached in ([False,True] if repetition%2==0 else [True,False]):
        calls = []
        def counted(raw, kind):
            calls.append(len(raw))
            return real_decode(raw,kind)
        serialization.deserialize_message = counted
        started = time.perf_counter()
        try:
            if cached:
                owner = CandidateBindingContext(snapshot,domain,limits,profile['pickup_id'],request.observation_id)
                bound = [owner.bind(contact,slot,rank=index) for index,slot in enumerate(slots)]
            else:
                bound = [bind_candidate_geometry(snapshot,domain,contact,slot,limits,
                    pickup_object_id=profile['pickup_id'],observation_id=request.observation_id,rank=index)
                    for index,slot in enumerate(slots)]
        finally:
            elapsed = time.perf_counter()-started
            serialization.deserialize_message = real_decode
        if expected is None:
            expected = bound
            (args.output/'outputs.json').write_text(json.dumps([asdict(item) for item in bound],indent=2)+'\n')
        assert bound == expected
        assert len(calls) == (1 if cached else len(slots))
        assert (snapshot.scene_cdr,snapshot.surface_cdr,snapshot.identity,domain.digest()) == original
        results.append(dict(repetition=repetition,request_context=cached,elapsed_s=elapsed,
            binds=len(slots),scene_deserializations=len(calls),same_outcomes=True,source_immutable=True))
medians = {str(cached): statistics.median(r['elapsed_s'] for r in results if r['request_context']==cached)
    for cached in (False,True)}
summary = dict(scope=__doc__,request_id=request.request_id,profile=str(args.profile),
    profile_sha256=hashlib.sha256(args.profile.read_bytes()).hexdigest(),
    profile_attachment_digest=record['inputs']['attachment']['digest'],
    private_scene_bytes=len(snapshot.scene_cdr),scene_sha256=hashlib.sha256(snapshot.scene_cdr).hexdigest(),
    model_sha256=model.identity_hash,association_path=profile['association_path'],
    revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
    dirty_count=len(subprocess.check_output(['git','status','--short'],text=True).splitlines()),
    source_sha256={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in
        [Path('src/luggage_planning/luggage_planning/joint_operation/candidates.py'),Path(__file__)]},
    paired_repetitions=3,results=results,median_seconds=medians,ratio=medians['True']/medians['False'],
    parity=True,source_immutable=True,missing=[],whole_pipeline_speedup='not_evaluated')
(args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({key:value for key,value in summary.items() if key not in ('source_sha256','results')},indent=2))
assert summary['ratio'] < 1.
