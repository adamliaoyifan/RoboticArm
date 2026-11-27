"""Pin response-backed G7 requests in original case/order without changing inputs."""
from pathlib import Path
from collections import Counter
import gzip, hashlib, json, subprocess, yaml
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2 as Service

ROOT = Path('/home/adamliao/work/elfin_humble_ws')
OUT = Path(__file__).resolve().parent
ARCHIVE = ROOT / 'docs/status/evidence/compact_capacity_exploration/20261126/evaluation_g7'

def sha(raw):
    return hashlib.sha256(raw).hexdigest()

def decode(base, entry, kind):
    stored = (base / entry['file']).read_bytes()
    assert sha(stored) == entry['stored_sha256']
    raw = gzip.decompress(stored)
    assert sha(raw) == entry['sha256']
    return deserialize_message(raw, kind)

rows, case_counts, identities = [], {}, []
for case in ('original3', 'seed0', 'seed1', 'seed2'):
    base = ARCHIVE / case / 'runtime/prepare'
    raw = (base / 'boundaries.jsonl').read_bytes()
    index = [json.loads(line) for line in raw.splitlines()]
    responses = {}
    for entry in index:
        if entry['boundary'] not in ('aperture_ik_response', 'atlas_ik_response'):
            continue
        response = decode(base, entry, Service.Response)
        assert response.request_id not in responses
        responses[response.request_id] = entry
    count = missing = raw_bytes = stored_bytes = 0
    model_hashes = set()
    for entry in index:
        if entry['boundary'] not in ('aperture_ik_request', 'atlas_ik_request'):
            continue
        request = decode(base, entry, Service.Request)
        if request.request_id not in responses:
            missing += 1
            continue
        response = responses.pop(request.request_id)
        rows.append(dict(case=case, request_id=request.request_id,
                         request_file=str(base/entry['file']), request_sha256=entry['sha256'],
                         stored_sha256=entry['stored_sha256'], response_file=str(base/response['file']),
                         response_sha256=response['sha256'], scene_sha256=request.scene_sha256,
                         model_sha256=request.model_sha256, budget_s=request.budget_s))
        model_hashes.add(request.model_sha256)
        count += 1
        raw_bytes += entry['bytes']
        stored_bytes += entry['stored_bytes']
    assert not responses
    xml = (ARCHIVE/case/'runtime/robot.urdf').read_text()
    semantic = (ARCHIVE/case/'runtime/robot.srdf').read_text()
    identity = sha((xml+semantic).encode())
    assert model_hashes == {identity}
    identities.append(identity)
    case_counts[case] = dict(count=count, requests_without_response=missing,
                            raw_bytes=raw_bytes, stored_bytes=stored_bytes, index_sha256=sha(raw))
assert len(rows) == 14459
assert len(set(identities)) == 1
kinematics_path = Path('/tmp/elfin-compact-capacity-20261126/install-production/elfin_moveit_config/share/elfin_moveit_config/config/kinematics.yaml')
config = {'/**': {'ros__parameters': dict(robot_description=xml, robot_description_semantic=semantic,
           robot_description_kinematics=yaml.safe_load(kinematics_path.read_text()))}}
(OUT/'model_parameters.yaml').write_text(yaml.safe_dump(config))
(OUT/'corpus.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
(OUT/'requests.txt').write_text(''.join(row['request_sha256']+' '+row['request_file']+'\n' for row in rows))
(OUT/'corpus_summary.json').write_text(json.dumps(dict(count=len(rows),cases=case_counts,
    model_sha256=identities[0],model_parameters_sha256=sha((OUT/'model_parameters.yaml').read_bytes()),
    kinematics_sha256=sha(kinematics_path.read_bytes()),requests_manifest_sha256=sha((OUT/'requests.txt').read_bytes()),
    input_revision='a876aff658416524b6d6091e62be8cbb4c6b6faa',
    implementation_revision=subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],text=True).strip()),indent=2)+'\n')
print(json.dumps(case_counts,indent=2))
