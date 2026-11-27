"""Pure in-memory producer controls, using frozen source and synthetic fixture."""
import sys, json
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
BASE=Path('/tmp/elfin-capacity-geometry-20261127')
for p in ('src/luggage_perception','src/luggage_perception/test','src/luggage_description'):
    sys.path.insert(0,str(BASE/p))
import numpy as np
from test_directed_suction_quality import context_inputs
from luggage_perception.directed_suction_quality import DirectedSuctionContext
from luggage_perception.pickup_view_evidence import PickupViewAcquisition
from luggage_perception.frozen_suction_observation import FrozenSuctionObservations
from luggage_perception.suction_acquisition_history import SuctionAcquisitionHistory

domain,hmap,model=context_inputs()
depth=np.full((8,12),1000,dtype='<f4'); region=np.ones((8,12),bool)
a=PickupViewAcquisition.capture(depth,region,SimpleNamespace(fx=120.,fy=120.,cx=5.,cy=3.),np.eye(4),
    stamp_ns=domain.stamp_ns,optical_frame_id='optical',instance_id=domain.instance_id,
    generation=domain.generation,region_source='instance_mask')
view=a.bind(domain); original=view.digest()
context=DirectedSuctionContext(domain,hmap,model,pickup_view=view)
depth[:]=42; region[:]=False; hmap.median_h[:]=99
assert view.digest()==original
assert not context._height_map.median_h.flags.writeable
now=[0.]
new_store=lambda limit=8*1024**2: FrozenSuctionObservations(max_records=4,max_bytes=limit,lifetime_s=10.,clock=lambda:now[0])
store=new_store(); token=store.retain('first','view',context)
owned=store.lookup(token); assert store.pickup_context(token).pickup_view is view
changed=replace(a,depth_mm=np.full((8,12),2000,dtype='<f4').tobytes()).bind(domain)
other=DirectedSuctionContext(domain,context._height_map,model,pickup_view=changed)
assert store.retain('first','view',other)==token
assert store.pickup_context(token).pickup_view is view
history=SuctionAcquisitionHistory(clock=lambda:now[0])
history.remember(domain,context=context); history.remember(domain,context=other)
assert history.context_for_digest(domain.digest()).pickup_view is None
assert store.pickup_context(token).pickup_view is view
now[0]=9.; assert store.retain('first','view',context)==token
now[0]=10.; assert store.lookup(token) is None and store.pickup_context(token) is None
now[0]=0.
probe=new_store(); qtoken=probe.retain('first','view',context.without_pickup_view('NONE'))
q=probe.pickup_context(qtoken).retained_observation_bytes
pressured=new_store(2*q)
pinned=pressured.retain('first','view',context); quality=pressured.lookup(pinned)
assert pressured.pickup_context(pinned).pickup_view is view
pressured.retain('other','view',context.without_pickup_view('NONE'))
assert pressured.lookup(pinned) is quality
assert pressured.pickup_context(pinned).pickup_view is None
reason=pressured.pickup_context(pinned).pickup_view_reason
assert reason=='FROZEN_PICKUP_VIEW_RESOURCE_EVICTED'
assert pressured.retain('first','view',context)==pinned
assert pressured.pickup_context(pinned).pickup_view is None
pressured.revoke('first','view'); assert pressured.lookup(pinned) is None
recreated=pressured.retain('first','view',context)
assert recreated.retention_id!=pinned.retention_id
pressured.revoke_all(); assert pressured.lookup(recreated) is None
assert not any(k=='rclpy' or k.startswith('rclpy.') for k in sys.modules)
result=dict(controls_passed=8,checks=['capture/sample immutability','same-binding different camera cannot replace original',
 'rolling camera conflict does not invalidate already-frozen camera','duplicate retain does not renew TTL',
 'camera-only eviction preserves exact quality identity','same-binding camera cannot be restored after eviction',
 'revoke removes old binding and recreation changes token','revoke_all removes retained entry'],
 camera_eviction_reason=reason,quality_bytes=q,camera_bytes=view.size_bytes,ros_imported=False,
 scope='in-memory producer controls only; no ROS/native planning/simulation or seed replay')
Path(__file__).with_name('controls.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
