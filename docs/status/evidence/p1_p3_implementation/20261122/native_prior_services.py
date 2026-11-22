"""Installed O service/reader control, synthetic source; no Gazebo or robot."""
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml
import rclpy
from rclpy.serialization import serialize_message
from ament_index_python.packages import get_package_prefix
from std_msgs.msg import Header
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_description.container_structure import ContainerStructure, project_structure, canonical_json
from luggage_mapping.observer import ObserverSnapshotPort, ObserverConfiguration
from luggage_mapping.session import OperationMapSession
from luggage_mapping.verified_empty import VerifiedEmptyRegion
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from uld_occ_observer.srv import IntegrateObservation

folder=Path(sys.argv[1]);folder.mkdir(exist_ok=False)
hull=cuboid_from_inner_size((1.,1.,1.),floor_z=.53).descriptor()
canonical=canonical_json(hull)
geometry=folder/'geometry.yaml';geometry.write_text(yaml.safe_dump(dict(schema='uld_geometry_export_v1',
    descriptor_json=canonical,descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest())))
model=ContainerStructure.from_record(dict(schema='uld_structure_v1',frame_id='container_link',length_unit='m',
    container_instance_id='SYNTHETIC-SERVICE-CONTROL',geometry_hash=hull['geometry_hash'],source_kind='metrology',
    source_sha256='a'*64,boxes=[dict(name='test-rib',center_container=[-.05,-.05,.98],dimensions=[.02]*3,
                                  quaternion_xyzw=[0,0,0,1],uncertainty_m=0.)]))
projection=folder/'structure.json';projection.write_text(canonical_json(project_structure(model,hull,.1)))
config=folder/'observer.yaml';config.write_text(yaml.safe_dump(dict(resolution_m=.1,depth_z_min_m=.01,
    depth_z_max_m=6.,clock_domain='ros',structure_file=str(projection.resolve()),
    verification_history_file=str((folder/'verification_history.yaml').resolve()),
    structure_sha256=hashlib.sha256(projection.read_bytes()).hexdigest(),scene_revision='fixture-scene',calibration_sha256='b'*64)))
executable=Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_node'
command=[str(executable),'--ros-args','-p','geometry_file:='+str(geometry.resolve()),'-p','config_file:='+str(config.resolve())]
(folder/'launch.json').write_text(json.dumps(dict(command=command,domain=os.environ['ROS_DOMAIN_ID'],
    executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),synthetic=True),indent=2))
log=(folder/'owner.log').open('wb')
process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
rclpy.init();node=rclpy.create_node('prior_service_control')
count=0

def call(client,request,deadline,stage, *, late_response=None):
    global count
    count+=1;prefix=folder/(str(count).zfill(3)+'_'+stage)
    prefix.with_suffix('.request.cdr').write_bytes(serialize_message(request))
    if not client.wait_for_service(timeout_sec=max(0.,min(5.,deadline-time.monotonic()))):
        raise TimeoutError('SERVICE_UNAVAILABLE:'+stage)
    future=client.call_async(request)
    while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
    if not future.done():raise TimeoutError('RPC_DEADLINE:'+stage)
    result=future.result();prefix.with_suffix('.response.cdr').write_bytes(serialize_message(result))
    return result

result=dict(passed=False,synthetic=True,nodes='O owner + read-only test client; no simulator/controller')
try:
    deadline=time.monotonic()+30.
    port=ObserverSnapshotPort(node,configuration=ObserverConfiguration.load(geometry,config),call=call,max_age_ms=30000)
    session=OperationMapSession(node,backend='observer',snapshot_port=port,scene_revision='fixture-scene',call=call)
    stamp=node.get_clock().now().to_msg()
    req=IntegrateObservation.Request(sensor_id='control',observation_id='ray',clock_domain='ros',
        geometry_hash=hull['geometry_hash'],epoch=1,
        cloud=create_cloud_xyz32(Header(stamp=stamp,frame_id='optical'),[(0.,0.,.9)]))
    req.uld_from_optical.header=Header(stamp=stamp,frame_id='container_link')
    req.uld_from_optical.child_frame_id='optical'
    req.uld_from_optical.transform.translation.x=-.45;req.uld_from_optical.transform.translation.y=-.05
    req.uld_from_optical.transform.translation.z=.98
    req.uld_from_optical.transform.rotation.y=2**-.5;req.uld_from_optical.transform.rotation.w=2**-.5
    integrated=call(node.create_client(IntegrateObservation,'/uld_occ_observer/integrate_observation'),req,deadline,'integrate')
    assert integrated.receipt.status=='INTEGRATED',integrated.receipt.status
    now=node.get_clock().now().nanoseconds
    record=VerifiedEmptyRegion('survey','SYNTHETIC-SERVICE-CONTROL',hull['geometry_hash'],model.sha256,
        'fixture-scene','b'*64,'c'*64,'synthetic-control','survey','ros',now,now+60*10**9,
        (-.5,-.5,.53),(.5,.5,1.53),0.)
    applied=session.apply_verified_empty(record,deadline=deadline)
    journal=folder/'verification_history.yaml'
    assert journal.is_file()
    journal_record=yaml.safe_load(journal.read_bytes())
    assert hashlib.sha256(journal_record['payload_yaml'].encode()).hexdigest()==journal_record['payload_sha256']
    assert yaml.safe_load(journal_record['payload_yaml'])[0]['verification_id']=='survey'
    snapshot=port.capture(scene_revision='fixture-scene',request_id='control',expected_epoch=1,
        expected_revision=None,deadline=deadline,require_latest=False)
    assert snapshot.source.verified_empty_sha256==applied.identity.verified_empty_sha256
    assert snapshot.volume.evidence_sources[4+10*(4+10*4)]==3
    assert snapshot.volume.states[9+10*(4+10*4)]==2  # measured occupied preserved
    assert snapshot.surface.record()['surface_z_container'][4][4]==.53  # no structural support
    assert snapshot.surface.record()['confidence'][5][5]=='verified_geometry'
    gate=KnownFreeVolume(evidence_from_volume(snapshot.volume))
    assert gate(dict(center_container=(-.05,-.05,.98),footprint=(.1,.1),size=(.1,.1,.1)))=='volume_occupied'
    port.invalidate_verified_empty(snapshot.source,reason='control-disturbance',begin_container=None,end_container=None,deadline=deadline)
    final=port.capture(scene_revision='fixture-scene',request_id='after',expected_epoch=1,
        expected_revision=None,deadline=deadline,require_latest=False)
    assert not final.source.verified_empty_sha256
    assert final.volume.states[5+10*(5+10*5)]==0
    assert final.volume.evidence_sources[4+10*(4+10*4)]==3
    while any(not future.done() for future in port._pending_releases) and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.01)
    port._await_releases(deadline)
    result.update(passed=True,calls=count,before=asdict(snapshot.source),after=asdict(final.source),
        journal_sha256=hashlib.sha256(journal.read_bytes()).hexdigest(),
        structural_cells=snapshot.volume.evidence_sources.count(3),verified_cells=snapshot.volume.evidence_sources.count(4))
finally:
    node.destroy_node();rclpy.shutdown()
    process.send_signal(signal.SIGINT)
    try:process.wait(timeout=10.)
    except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5.)
    log.close();result['owner_exit_code']=process.returncode
    (folder/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
