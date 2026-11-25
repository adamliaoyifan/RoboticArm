"""Record the user's same-owner review authority after measured offline/startup gates."""
import hashlib
import json
from pathlib import Path
r=Path(__file__).resolve().parent.parent
contract=r/'contract';bundle=contract/'dispatch_bundle.json'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
a=read(bundle);audit=r/'engineering/offline_review.json'
assert read(audit)['passed'] and read(audit)['bundle_sha256']==sha(bundle)
summary=Path(a['rehearsal_summary']);s=read(summary)
assert s['outcome']=='STARTUP_READY' and s['scored_units']==0
manifest=Path(s['attempts'][-1]['evidence'])/'manifest.json';m=read(manifest)
assert m['capture_complete'] and not m['missing'] and m['residuals_after']==[] and m['start_authorized'] is False
loaded=m['metrics_capture_health']['loaded_control_libraries']
renderers={p:d for p,d in loaded.items() if 'rendering6' in p}
assert len(renderers)==2 and all('/install-production/ignition_rendering_vendor/' in p and sha(Path(p))==d for p,d in renderers.items())
sensors={p:d for p,d in loaded.items() if 'sensors6-gpu_lidar' in p}
assert len(sensors)==1 and all('/install-production/ignition_sensors_vendor/' in p and sha(Path(p))==d for p,d in sensors.items())
release=dict(authority_role='reviews',live_authorized=True,bundle_sha256=sha(bundle),
    product_revision=a['product_revision'],scope='current-policy-capacity-certification-reserve',
    independent_of_implementation=False,reviewer_is_implementer=True,reviewer_agent='codex',
    evaluator_agent='codex',evaluator_may_issue_release=True,
    authority_basis_sha256=sha(Path(a['review_authority']['user_decision'])),
    offline_audit=dict(path=str(audit),sha256=sha(audit)),rehearsal_sha256=sha(summary),
    rehearsal_identity_sha256=sha(summary.parent/'identity.json'),rehearsal_manifest_sha256=sha(manifest),
    actual_renderers=renderers,actual_sensors=sensors,scored_retries=0)
with (contract/'reviews_live_release.json').open('x') as f:json.dump(release,f,indent=2);f.write('\n')
print(json.dumps(dict(release_sha256=sha(contract/'reviews_live_release.json'),same_owner=True,renderer_count=len(renderers))))
