import json,time,sys
from pathlib import Path
p=Path(sys.argv[1]);p.parent.mkdir();time.sleep(16);failure=time.monotonic();s=dict(stage='box1_prepare',outcome='refused',begin=failure-1,elapsed_s=1.)
def write(rows):
 t=p.with_suffix('.pending');t.write_text(json.dumps(dict(stages=rows)));t.replace(p)
write([s]);time.sleep(2);hold=dict(stage='failure_stationary_capture',outcome='running',begin=time.monotonic());write([s,hold]);time.sleep(25);hold.update(outcome='pass',elapsed_s=25.);write([s,hold])
