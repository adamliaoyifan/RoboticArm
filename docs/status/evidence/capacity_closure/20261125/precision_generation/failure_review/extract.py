"""Decode each recorded prepare response through the installed official decoder."""
from pathlib import Path
import json,sys,hashlib
from collections import Counter
work=Path('/home/adamliao/.cache/elfin-capacity-precision-20261126')
sys.path.insert(0,str(work/'scripts/production'))
from timing_report import driver_message
r=Path(__file__).resolve().parent
run=r.parent/'evaluation/original3'
d=json.loads((run/'driver/manifest.json').read_text())
rows=[x for x in d['records'] if x['file'].endswith('_prepare_response.cdr')]
for i,row in enumerate(rows,1):
 message=driver_message(run,row);trace=json.loads(message.trace_json)
 (r/f'box{i}_trace.json').write_text(json.dumps(trace,indent=2)+'\n')
 print(i,message.reason,'types',Counter(x[0] for x in trace))
(r/'identity.json').write_text(json.dumps({str(run/'driver'/x['file']):hashlib.sha256((run/'driver'/x['file']).read_bytes()).hexdigest() for x in rows},indent=2)+'\n')
