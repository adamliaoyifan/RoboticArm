"""Read preserved first four native responses; never query the running receiver."""
import gzip,json
from pathlib import Path
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2
base=Path(__file__).resolve().parent
rows=[]
for path in sorted((base/'carry_native01').glob('*_ik_response.cdr.gz'))[:4]:
 response=deserialize_message(gzip.decompress(path.read_bytes()),RefineSnapshotToolTargetV2.Response)
 rows.append(dict(request_id=response.request_id,complete=response.complete,success=response.success,reason=response.reason,
 elapsed_s=response.elapsed_s,checked_states=response.checked_states,diagnostics=json.loads(response.diagnostics_json)))
print(json.dumps(dict(controls=rows,request_files=len(list((base/'carry_native01').glob('*_ik_request.cdr.gz')))),indent=2))
