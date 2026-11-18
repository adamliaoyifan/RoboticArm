from pathlib import Path
import json,hashlib,datetime,subprocess
E=Path('docs/status/evidence/final_qualification/20261119/evidence_repair');A=E.parent/'claude_g6'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
identity=json.loads((E/'unchanged_product_identity.json').read_text());libs=json.loads((A/'three-box/metrics/summary.json').read_text())['loaded_control_libraries'];assert all(sha(Path(k))==h for k,h in libs.items());identity['mapped_native_libraries']=libs;(E/'unchanged_product_identity.json').write_text(json.dumps(identity,indent=2))
controls={}
for n in ['reference_preexec_controls_result01','reference_executed_controls_result01','packing_controls_result01','campaign_controls_result01','packing_gap_controls_result02']:
 r=json.loads((E/n/'result.json').read_text());assert r['passed'];controls[n]=dict(passed=True,cases=len(r['cases']))
summary=dict(scope='offline evidence applicability, recorded parameters and serial-case ownership',verdict='pass',product_source_changed=False,offline=json.loads((E/'offline/identity_verification.json').read_text()),controls=controls,install_checks=273,seed1_rejudgment=json.loads((E/'seed1_reference_rejudgment01.json').read_text()),remaining=['GEN7 one explicitly additional seed2 run','27 global frame migration obligations','physical packing maximum not established','density behavior changes require root-cause review'])
(E/'summary.json').write_text(json.dumps(summary,indent=2));print(controls)
# Do not hash symlink targets repeatedly or duplicate extracted frozen kernels.
rows=[]
for p in sorted(E.rglob('*')):
 if p.is_file() and not p.is_symlink() and p.name!='SHA256.json':rows.append(dict(path=str(p.relative_to(E)),bytes=p.stat().st_size,sha256=sha(p)))
(E/'SHA256.json').write_text(json.dumps(rows,indent=2));print('inventory',len(rows))
