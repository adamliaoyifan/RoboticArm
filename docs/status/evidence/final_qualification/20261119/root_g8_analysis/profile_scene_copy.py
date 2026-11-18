"""One offline profile of the three phase-copy operations; no ROS node/calls.

Run after scored cases finish. This isolates recorded-scene copy cost, not the
historical full candidate function or a statistical performance comparison.
"""
import argparse,copy,cProfile,hashlib,io,json,pstats,sys,time
from pathlib import Path
sys.path.insert(0,'scripts/production')
from packing_diagnosis.evidence import boundary_rows,boundary_message,split_requests
from luggage_msgs.srv import CheckGraspLocalPaths
from rclpy.serialization import serialize_message
p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();groups=split_requests(boundary_rows(a.run));row=next(r for r in groups[2] if r['boundary']=='local_request');m=boundary_message(a.run,row,CheckGraspLocalPaths.Request);source=bytes(serialize_message(m.scene));profile=cProfile.Profile();durations=[];hashes=[];semantic_equal=[]
profile.enable()
for phase in ('pick','carry','retreat'):
 t=time.monotonic();private=copy.deepcopy(m.scene);copied=time.monotonic();raw=serialize_message(private);finished=time.monotonic();durations.append(dict(phase=phase,deepcopy_s=copied-t,serialize_s=finished-copied));hashes.append(hashlib.sha256(raw).hexdigest());semantic_equal.append(private==m.scene)
profile.disable();assert all(semantic_equal), 'copied scene semantic mismatch'
text=io.StringIO();pstats.Stats(profile,stream=text).sort_stats('cumulative').print_stats(25)
a.output.mkdir();(a.output/'profile.txt').write_text(text.getvalue());profile.dump_stats(str(a.output/'profile.pstats'))
result=dict(scope='offline subfunction cost, three required phase copies from one actual recorded native scene',run=str(a.run),input_request_file=row['file'],input_request_sha256=row['sha256'],scene_sha256=hashlib.sha256(source).hexdigest(),scene_bytes=len(source),world_collision_objects=len(m.scene.world.collision_objects),mesh_vertices=sum(len(mesh.vertices) for obj in m.scene.world.collision_objects for mesh in obj.meshes),durations=durations,copy_sum_s=sum(x['deepcopy_s'] for x in durations),serialize_sum_s=sum(x['serialize_s'] for x in durations),output_hashes=hashes,copied_message_semantic_equal=semantic_equal,serialized_byte_equal=[h==hashlib.sha256(source).hexdigest() for h in hashes],script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),limitations=['Native scene already has its phase payload; this is not an exact replay of every historical bound candidate.','CDR byte equality is not a semantic invariant: serialization padding may differ; exact raw hashes and message equality are recorded separately.','cProfile adds overhead; use to locate computation, not assign a historical wall-time fraction.','Live bound_candidate duration is measured independently in the original trace.'])
(a.output/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
