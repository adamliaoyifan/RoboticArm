
import argparse, json, signal, sys, time
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--evidence',type=Path,required=True)
a,rest=p.parse_known_args()
root=Path(__file__).resolve().parents[2]
calls_path=root/'calls.json'
calls=json.loads(calls_path.read_text()) if calls_path.exists() else []
calls.append(sys.argv[1:]); calls_path.write_text(json.dumps(calls))
cases=json.loads((root/'cases.json').read_text())
case=cases[min(len(calls)-1,len(cases)-1)]
if case.get('ignore_interrupt'): signal.signal(signal.SIGINT,signal.SIG_IGN)
time.sleep(case.get('delay',0))
a.evidence.mkdir(parents=True)
if case.get('no_manifest'): sys.exit(1)
ready=case.get('ready',False)
m=dict(start_authorized=case.get('start',False),three_box=False,
    capture_complete=case.get('capture',True),missing=[],
    residuals_after=case.get('residuals',[]),stages=case.get('stages',[]),
    suction_input_capture={'audit':{'selected_count':case.get('selected',0)}},
    outcome='STARTUP_READY' if ready else 'INCOMPLETE')
(a.evidence/'manifest.json').write_text(json.dumps(m))
probe=a.evidence/'startup/controller_manager'; probe.mkdir(parents=True)
(probe/'result.json').write_text(json.dumps({'outcome':{'reason':
    case.get('probe_reason','CONTROLLER_MANAGER_SERVICE_UNAVAILABLE')}}))
(a.evidence/'launch.log').write_text(case.get('log','connected to service!!'))
if case.get('drift'): (root/'src/package/source.py').write_text('changed')
if case.get('new_source'): (root/'src/package/added.py').write_text('new')
sys.exit(0 if ready else 1)
