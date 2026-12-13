"""Bounded authentic candidate profile; replaces planner before any native solve."""
import sys, json, threading, cProfile, pstats, time
from pathlib import Path
ROOT=Path('/home/adamliao/work/elfin_humble_ws')
sys.path.insert(0,str(ROOT/'scripts/production'))

from preparation_replay_fixture import build_fixture,parameters,create_prepare_node
from preparation_replay_context import replay_ros_stamp_ns
from luggage_planning.joint_operation.connection_configuration import ConnectionConfiguration
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_perception.frozen_suction_service import register_frozen_suction_services
from luggage_perception.ros_suction_domain import domain_to_message
from luggage_planning.joint_operation.bound_target_prefilter import BoundTargetPrefilter
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import MultiThreadedExecutor
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from luggage_msgs.srv import PrepareJointOperationV2
E=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).parent
E.mkdir(parents=True,exist_ok=True)
LIMIT=int(sys.argv[2]) if len(sys.argv)>2 else 128
folder=ROOT/'docs/status/evidence/planning_optimization_0_4/20261209/recapture/inputs03'
f=build_fixture(folder,json.loads((folder/'manifest.json').read_text()),0)
_,params=parameters(folder,json.loads((folder/'manifest.json').read_text()),f,E/('capture_'+str(time.monotonic_ns())),ConnectionConfiguration(),repair=True)
rclpy.init(domain_id=213)
h=Node('p1_frozen_inputs',parameter_overrides=[Parameter('frozen_suction_lifetime_s',value=1200.)])
h.handler=register_frozen_suction_services(h,context_provider=lambda:f['context'],model_provider=lambda:f['context']._model)
n=create_prepare_node(f,params)
clock=Clock();clock.clock.sec,clock.clock.nanosec=divmod(replay_ros_stamp_ns(f['request'],f['context'].domain.stamp_ns),10**9)
pub=h.create_publisher(Clock,'/clock',10);timer=h.create_timer(.05,lambda:pub.publish(clock))
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(h);ex.add_node(n)
t=threading.Thread(target=ex.spin,daemon=True);t.start()
time.sleep(.3)
n._domain(domain_to_message(f['context'].domain))
j=JointState(name=list(OPERATION_JOINTS),position=list(f['request'].start_joints));j.header.stamp.sec,j.header.stamp.nanosec=divmod(f['request'].robot_state_stamp_ns,10**9);n._joints(j)
class Done(BaseException):pass
import hashlib,inspect
from luggage_planning.joint_operation.placement_frontier import FrontierRanking
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.search_keys import input_key
mode=sys.argv[3]
if mode=='old':
    import importlib.util
    import luggage_planning.joint_operation.bound_target_prefilter as bound_module
    baseline=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_optimization_closure/20261209/p1/prefilter_before.py')
    spec=importlib.util.spec_from_file_location('p1_prefilter_before',baseline)
    old=importlib.util.module_from_spec(spec);sys.modules[spec.name]=old;spec.loader.exec_module(old)
    bound_module.prefilter_place_targets=old.prefilter_place_targets
    bound_module.TargetSceneIndex=old.TargetSceneIndex
# Freeze only injected scheduling clock, so wall-time slicing cannot change
# the bounded traversal. Real suction service deadlines remain in force.
fixed=time.monotonic()
# Keep production real clock for RPC freshness and contact deadlines.
records=dict(candidates=[],scores=[],admissions=[],batches=[])
old_prefilter=BoundTargetPrefilter.__call__
def capture(self,bound):
    result=old_prefilter(self,bound)
    records['candidates'].append((bound.candidate_id,input_key('bound',bound),result.record()))
    return result
BoundTargetPrefilter.__call__=capture
old_admit=BoundPlacementAdmission.__call__
def admit(self,bound):
    verdict=old_admit(self,bound)
    records['admissions'].append((bound.candidate_id,dict(verdict)))
    return verdict
BoundPlacementAdmission.__call__=admit
def generate(identity,start,source,**kwargs):
    source.visit_s=1200.  # Fixture-only: raw-item bound determines batch end.
    old_score=source.score
    def score(row):
        result=old_score(row)
        records['scores'].append((row[0].candidate_id,result))
        return result
    source.score=score
    while not source.done:
        batch=source.next_batch()
        records['batches'].append(dict(raw_count=source.raw_count,admitted_count=source.admitted_count,
            selected=[(p.key,p.score,p.order,tuple(p.alternative_order)) for p in batch]))
        if len(records['candidates'])>=LIMIT:break
    if len(records['candidates'])<LIMIT:raise RuntimeError('INSUFFICIENT_CANDIDATES')
    raise Done()
n.preparation.planner.prepare=generate
profile=cProfile.Profile(); profile.enable()
began=time.process_time();wall=time.monotonic()
try:
    response=n._prepare(f['request'],PrepareJointOperationV2.Response())
    raise RuntimeError('PREFIX_NOT_REACHED:'+response.reason)
except Done:pass
finally:
    cpu=time.process_time()-began;elapsed=time.monotonic()-wall
    profile.disable()
    profile.dump_stats(str(E/"functions.prof"))
    with (E/"functions.txt").open("w") as out:pstats.Stats(profile,stream=out).sort_stats("cumulative").print_stats(60)
    (E/'ordered.json').write_text(json.dumps(records,sort_keys=True,separators=(',',':')))
    modules=[sys.modules[x] for x in ('luggage_planning.joint_operation.preparation',
        'luggage_planning.joint_operation.placement_frontier','luggage_planning.joint_operation.position_batches','luggage_planning.joint_operation.target_geometry_prefilter')]
    result=dict(mode=mode,cpu_s=cpu,wall_s=elapsed,native_calls=0,
        counts={k:len(v) for k,v in records.items()},
        ordered_sha256=hashlib.sha256((E/'ordered.json').read_bytes()).hexdigest(),
        imported={m.__file__:hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest() for m in modules},
        scheduling_clock='real; fixture visit_s1200 so existing raw-item bound closes batches',scope='complete batches until at least128 screenings')
    (E/'result.json').write_text(json.dumps(result,indent=2))
    ex.shutdown();t.join(timeout=5.);n.destroy_node();h.destroy_node()
    if rclpy.ok():rclpy.shutdown()
