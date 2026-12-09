"""Replay exact captured bound targets against their frozen obstacle index."""
import sys,pickle,json,time,importlib.util,hashlib,statistics
from pathlib import Path
from types import SimpleNamespace
import numpy as np

from luggage_planning.joint_operation import bound_target_prefilter as bound_module
from luggage_planning.joint_operation.target_geometry_prefilter import prefilter_place_targets
E=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_optimization_closure/20261209/p1')
spec=importlib.util.spec_from_file_location('p1_prefilter_before',E/'prefilter_before.py')
old=importlib.util.module_from_spec(spec);sys.modules[spec.name]=old;spec.loader.exec_module(old)
raw=(E/'indexed_deeper/bindings.pkl').read_bytes();rows=pickle.loads(raw)
for index,_,_ in rows:
    index.world_centres=np.asarray([other[0] for _,_,other,_ in index.boxes],dtype=np.float64).reshape(-1,3)
    index.world_extents=np.asarray([np.abs(other[1])@half for _,_,other,half in index.boxes],dtype=np.float64).reshape(-1,3)
    if not hasattr(index,'world_half_extents'):
        index.world_half_extents=tuple(np.abs(other[1])@half for _,_,other,half in index.boxes)
flags=SimpleNamespace(is_diff=False,robot_state=SimpleNamespace(is_diff=False,attached_collision_objects=()))
checker=bound_module.BoundTargetPrefilter.__new__(bound_module.BoundTargetPrefilter)
checker.recorder=None;checker.scene_flags=flags
rounds=[]
for iteration in range(3):
 times={}
 for mode in (('old','new') if iteration%2==0 else ('new','old')):
    bound_module.prefilter_place_targets=old.prefilter_place_targets if mode=='old' else prefilter_place_targets
    began=time.process_time()
    results=[]
    for index,bound,expected in rows:
        checker.index=index
        result=checker(bound)
        assert result.record()==expected.record()
        results.append(result.record())
    times[mode]=time.process_time()-began
 rounds.append(times)
report=dict(samples=len(rows),rounds=rounds,exact_result_equality=True,
    median_cpu_s={mode:statistics.median(r[mode] for r in rounds) for mode in ('old','new')},
    fixture_sha256=hashlib.sha256(raw).hexdigest(),
    scope='1024 authentic bound prefilters with frozen index; repeated calls, no native',
    baseline_source_sha256=hashlib.sha256((E/'prefilter_before.py').read_bytes()).hexdigest())
(Path('/tmp/elfin-planning-step1-4/docs/status/evidence/planning_step1_4/20261209')/'aabb_microbenchmark.json').write_text(json.dumps(report,indent=2));print(report)
