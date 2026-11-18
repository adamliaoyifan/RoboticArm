import json,sys
from pathlib import Path
sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import boundary_rows,boundary_message
from luggage_msgs.srv import CheckGraspLocalPaths
A=Path('docs/status/evidence/final_qualification/20261119/claude_g8/capacity-0');rows=boundary_rows(A);row=[r for r in rows if r['boundary']=='local_request'][-1];m=boundary_message(A,row,CheckGraspLocalPaths.Request);print('fields',m.get_fields_and_field_types());
for k,t in m.get_fields_and_field_types().items():
 x=getattr(m,k)
 if hasattr(x,'get_fields_and_field_types'):print(k,x.get_fields_and_field_types())
