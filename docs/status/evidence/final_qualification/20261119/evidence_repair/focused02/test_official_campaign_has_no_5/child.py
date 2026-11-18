import argparse,json,signal,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--evidence',type=Path);p.add_argument('--mode');p.add_argument('--counter',type=Path)
a=p.parse_args();a.evidence.mkdir(parents=True)
with a.counter.open('a') as f:f.write(a.mode+'\n')
def stop(number,frame):
 with (a.evidence/'signals.txt').open('a') as f:f.write(str(number)+'\n')
 time.sleep(.35)
 (a.evidence/'cleanup_done').write_text('done')
 raise SystemExit(0)
signal.signal(signal.SIGINT,stop)
if a.mode=='wait':
 (a.evidence/'ready').write_text('ready')
 while True:time.sleep(.01)
if a.mode=='missing':raise SystemExit(1)
run={'capture_complete':a.mode!='capture','missing':[],'residuals_after':[],'outcome':'BOX_LIMIT_REACHED' if a.mode=='healthy' else 'INCOMPLETE','box_count':1}
driver={'capture_complete':True,'completed_boxes':[{'index':1}] if a.mode=='healthy' else [],'stop_classification':{'healthy':'experiment_limit','search':'search_incomplete','execute':'execution_failed'}.get(a.mode,'unclassified_failure')}
(a.evidence/'driver').mkdir();(a.evidence/'manifest.json').write_text(json.dumps(run));(a.evidence/'driver/manifest.json').write_text(json.dumps(driver))
raise SystemExit(0 if a.mode=='healthy' else 1)
