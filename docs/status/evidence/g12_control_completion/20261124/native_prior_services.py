"""Installed O service/reader control, synthetic source; no Gazebo or robot."""
from dataclasses import asdict, replace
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
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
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
# P3-04: valid file, deliberately wrong *configured* SHA. Never recompute the
# configured value from this file. Exercise both reader and native ROS startup.
bad_config=folder/'bad-sha.yaml'
bad_values=yaml.safe_load(config.read_text())
actual_sha=bad_values['structure_sha256']
bad_values['structure_sha256']='0'*64
assert actual_sha != bad_values['structure_sha256']
bad_config.write_text(yaml.safe_dump(bad_values))
try:
    ObserverConfiguration.load(geometry,bad_config)
except ValueError as error:
    reader_error=str(error)
    assert 'STRUCTURE_ARTIFACT_CORRUPT' in reader_error,reader_error
else:
    raise AssertionError('Python reader accepted mismatching configured SHA')
bad_command=[str(executable),'--ros-args','-p','geometry_file:='+str(geometry.resolve()),
             '-p','config_file:='+str(bad_config.resolve())]
started=time.monotonic()
bad=subprocess.Popen(bad_command,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
try:
    stdout,stderr=bad.communicate(timeout=10.)
finally:
    if bad.poll() is None:
        bad.terminate();bad.communicate(timeout=5.)
(folder/'bad-sha.stdout').write_bytes(stdout)
(folder/'bad-sha.stderr').write_bytes(stderr)
assert bad.returncode == 3,bad.returncode
assert b'STRUCTURE_ARTIFACT_CORRUPT' in stdout+stderr,(stdout,stderr)
assert hashlib.sha256(projection.read_bytes()).hexdigest()==actual_sha
(folder/'structure_sha_mismatch.json').write_text(json.dumps(dict(
    command=bad_command,exit_code=bad.returncode,elapsed_s=time.monotonic()-started,
    configured_sha256=bad_values['structure_sha256'],actual_sha256=actual_sha,
    reader_error=reader_error,expected_reason='STRUCTURE_ARTIFACT_CORRUPT'),indent=2)+'\n')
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

auxiliary=[]
def record_release(stage,message):
    path=folder/(str(len(auxiliary)).zfill(3)+'_'+stage+'.cdr')
    path.write_bytes(serialize_message(message));auxiliary.append(stage)

result=dict(passed=False,synthetic=True,nodes='O owner + read-only test client; no simulator/controller')
try:
    deadline=time.monotonic()+30.
    port=ObserverSnapshotPort(node,configuration=ObserverConfiguration.load(geometry,config),call=call,max_age_ms=30000,recorder=record_release)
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
    # P2-01: same measured session and exact target before/after legal authority.
    # Real bound placement includes hull, support, volume and release envelope.
    identity_transform=Transform((0.,0.,0.),(0.,0.,0.,1.))
    placement_target=Transform((.15,.15,.58),(0.,0.,0.,1.))
    placement_geometry=freeze_geometry((.1,.1,.1),(0.,0.,.05),(1.,0.,0.,0.),
        EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    def placement_verdict(owned_snapshot,label):
        gate=BoundPlacementAdmission(owned_snapshot.surface,owned_snapshot.volume,
            identity_transform,release_gap_m=.05,replay_store=folder/('placement-'+label))
        return gate.check(placement_geometry,placement_target,candidate_id='verified-clear-positive')
    before_prior=port.capture(scene_revision='fixture-scene',request_id='before-prior',
        expected_epoch=1,expected_revision=None,deadline=deadline,require_latest=False)
    before_placement=placement_verdict(before_prior,'before')
    assert before_placement['accepted'] is False,before_placement
    assert before_placement['reason']=='volume_unknown',before_placement
    now=node.get_clock().now().nanoseconds
    record=VerifiedEmptyRegion('survey','SYNTHETIC-SERVICE-CONTROL',hull['geometry_hash'],model.sha256,
        'fixture-scene','b'*64,'c'*64,'synthetic-control','survey','ros',now,now+60*10**9,
        (-.5,-.5,.53),(.5,.5,1.53),0.)
    # Mutate typed wire fields so rejection is observed at the installed owner,
    # not only in Python record construction.
    from copy import deepcopy
    from uld_occ_observer.srv import ApplyVerifiedEmpty
    client=node.create_client(ApplyVerifiedEmpty,'/uld_occ_observer/apply_verified_empty')
    failures=[]
    changes=[('container_instance_id','other','VERIFICATION_MODEL_MISMATCH'),
        ('geometry_hash','other','VERIFICATION_MODEL_MISMATCH'),
        ('structure_model_sha256','d'*64,'VERIFICATION_MODEL_MISMATCH'),
        ('scene_revision','other','VERIFICATION_MODEL_MISMATCH'),
        ('calibration_sha256','d'*64,'VERIFICATION_MODEL_MISMATCH'),
        ('source_sha256','','VERIFICATION_MODEL_MISMATCH'),
        ('source_kind','operator_only','VERIFICATION_SCAN_SOURCE_REQUIRED'),
        ('acquired_stamp_ns',now+120*10**9,'VERIFICATION_NOT_CURRENT'),
        ('expires_stamp_ns',now-1,'VERIFICATION_NOT_CURRENT')]
    for field,value,expected in changes:
        message=record.to_message();setattr(message,field,value)
        request=ApplyVerifiedEmpty.Request(expected_epoch=1,geometry_hash=hull['geometry_hash'],
            config_digest=port.config.config_digest,region=message)
        response=call(client,request,deadline,'reject_'+field)
        assert response.status==expected,(field,response.status,expected)
        failures.append(dict(field=field,status=response.status))
    result['native_identity_negatives']=failures
    applied=session.apply_verified_empty(record,deadline=deadline)
    repeated=session.apply_verified_empty(record,deadline=deadline)
    assert repeated.identity.map_revision==applied.identity.map_revision
    conflict=ApplyVerifiedEmpty.Request(expected_epoch=1,geometry_hash=hull['geometry_hash'],
        config_digest=port.config.config_digest,region=replace(record,source_sha256='d'*64).to_message())
    response=call(client,conflict,deadline,'id_conflict')
    assert response.status=='VERIFICATION_ID_CONFLICT',response.status
    result['idempotence_and_conflict']=True
    from uld_occ_observer.srv import InitializeEmpty
    initialize=node.create_client(InitializeEmpty,'/uld_occ_observer/initialize_empty')
    mixed=InitializeEmpty.Request(expected_epoch=1,geometry_hash=hull['geometry_hash'],
        config_digest=port.config.config_digest,declaration_id='forbidden-full-empty',declared_by='control')
    response=call(initialize,mixed,deadline,'mixed_prior_then_full_empty')
    assert response.status=='MIXED_INITIAL_CONDITION',response.status
    result['prior_then_full_empty_refused']=True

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
    after_placement=placement_verdict(snapshot,'verified')
    assert after_placement['accepted'] is True,after_placement
    assert after_placement['reason'] is None,after_placement
    # The centre column was not made free by the single synthetic sensor ray.
    positive_index=6+10*(6+10*0)
    assert before_prior.volume.states[positive_index]==0
    assert snapshot.volume.states[positive_index]==1
    assert snapshot.volume.evidence_sources[positive_index]==4
    (folder/'verified_empty_placement.json').write_text(json.dumps(dict(
        before=before_placement,after=after_placement,
        before_source=asdict(before_prior.source),after_source=asdict(snapshot.source),
        centre_cell=dict(index=positive_index,before_state=0,after_state=1,evidence_source=4),
        sensor_observed_revision_before=before_prior.source.observed_revision,
        sensor_observed_revision_after=snapshot.source.observed_revision),indent=2)+'\n')
    assert before_prior.source.observed_revision==snapshot.source.observed_revision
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
    # Real owner / real IO controls. They run before the final pass verdict.
    duplicate_log=folder/'duplicate_owner.log'
    with duplicate_log.open('wb') as duplicate_output:
        duplicate=subprocess.Popen(command,stdout=duplicate_output,stderr=subprocess.STDOUT)
        try:
            duplicate.wait(timeout=10.)
        finally:
            if duplicate.poll() is None:
                duplicate.terminate();duplicate.wait(timeout=5.)
    assert duplicate.returncode != 0
    assert b'VERIFICATION_HISTORY_ALREADY_OWNED' in duplicate_log.read_bytes()
    history_before=hashlib.sha256(journal.read_bytes()).hexdigest()
    # Occupy the exact O_EXCL temporary name, independent of chmod/root.
    blocked=Path(str(journal)+'.tmp.'+str(process.pid))
    blocked.write_bytes(b'CONTROL: never overwrite this file')
    failed_record=replace(record,verification_id='disk-failure')
    try:
        try:
            session.apply_verified_empty(failed_record,deadline=deadline)
        except Exception as error:
            assert 'VERIFICATION_HISTORY_WRITE_FAILED' in str(error),repr(error)
        else:
            raise AssertionError('Failed durable write was accepted')
        assert hashlib.sha256(journal.read_bytes()).hexdigest()==history_before
        failed_snapshot=port.capture(scene_revision='fixture-scene',request_id='failed-write',
            expected_epoch=1,expected_revision=None,deadline=deadline,require_latest=False)
        assert not failed_snapshot.source.verified_empty_sha256
    finally:
        blocked.unlink()
    # End the actual native process, then import the same journal in a new owner.
    process.send_signal(signal.SIGINT);process.wait(timeout=10.)
    process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+30.
    from uld_occ_observer.srv import GetSnapshot
    # Wait for discovery of the replacement; no mutation retry is performed.
    probe=GetSnapshot.Request(expected_epoch=1,max_age_ms=30000)
    response=call(node.create_client(GetSnapshot,'/uld_occ_observer/get_snapshot'),probe,deadline,'restart_no_data')
    assert response.status=='NO_DATA',response.status
    req.cloud.header.stamp=node.get_clock().now().to_msg()
    req.uld_from_optical.header.stamp=req.cloud.header.stamp
    req.observation_id='restart-independent-ray'
    response=call(node.create_client(IntegrateObservation,'/uld_occ_observer/integrate_observation'),req,deadline,'restart_integrate')
    assert response.receipt.status=='INTEGRATED',response.receipt.status
    # New ports avoid pending lease ownership from the exited owner.
    port=ObserverSnapshotPort(node,configuration=ObserverConfiguration.load(geometry,config),call=call,max_age_ms=30000,recorder=record_release)
    session=OperationMapSession(node,backend='observer',snapshot_port=port,scene_revision='fixture-scene',call=call)
    try:
        session.apply_verified_empty(record,deadline=deadline)
    except Exception as error:
        assert 'VERIFICATION_NO_LONGER_ACTIVE' in str(error),repr(error)
    else:
        raise AssertionError('Restart revived previously issued authority')
    restarted=port.capture(scene_revision='fixture-scene',request_id='restart',expected_epoch=1,
        expected_revision=None,deadline=deadline,require_latest=False)
    assert not restarted.source.verified_empty_sha256
    # Rejected write must not tombstone the new verification id.
    fresh=replace(failed_record,acquired_stamp_ns=node.get_clock().now().nanoseconds,
        expires_stamp_ns=node.get_clock().now().nanoseconds+60*10**9)
    assert session.apply_verified_empty(fresh,deadline=deadline).identity.verified_empty_sha256
    result['durable_owner_controls']=dict(flock=True,real_exclusive_write_failure=True,
        failed_write_no_mutation=True,restart_tombstone=True,new_authority_positive=True)
    port._await_releases(deadline)
    process.send_signal(signal.SIGINT);process.wait(timeout=10.)
    # Reverse ordering uses another fresh history; original journal is preserved.
    fresh_config=folder/'legacy-config.yaml'
    fresh_values=yaml.safe_load(config.read_text())
    fresh_values['verification_history_file']=str((folder/'legacy-history.yaml').resolve())
    fresh_config.write_text(yaml.safe_dump(fresh_values))
    legacy_command=[str(executable),'--ros-args','-p','geometry_file:='+str(geometry.resolve()),
                    '-p','config_file:='+str(fresh_config.resolve())]
    (folder/'legacy_launch.json').write_text(json.dumps(dict(command=legacy_command),indent=2))
    process=subprocess.Popen(legacy_command,stdout=log,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+30.
    legacy_digest=ObserverConfiguration.load(geometry,fresh_config).config_digest
    mixed.config_digest=legacy_digest
    response=call(initialize,mixed,deadline,'legacy_full_empty_positive')
    assert response.status=='OK',response.status
    legacy_apply=ApplyVerifiedEmpty.Request(expected_epoch=response.identity.epoch,
        geometry_hash=hull['geometry_hash'],config_digest=legacy_digest,region=fresh.to_message())
    response=call(client,legacy_apply,deadline,'mixed_full_empty_then_prior')
    assert response.status=='MIXED_INITIAL_CONDITION',response.status
    result['full_empty_then_prior_refused']=True
    result.update(passed=True,calls=count,before=asdict(snapshot.source),after=asdict(final.source),
        journal_sha256=hashlib.sha256(journal.read_bytes()).hexdigest(),
        structural_cells=snapshot.volume.evidence_sources.count(3),verified_cells=snapshot.volume.evidence_sources.count(4))
finally:
    node.destroy_node();rclpy.shutdown()
    process.send_signal(signal.SIGINT)
    try:process.wait(timeout=10.)
    except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5.)
    log.close();result['owner_exit_code']=process.returncode
    result['auxiliary_release_requests']=auxiliary.count('observer_release_request')
    result['auxiliary_release_responses']=auxiliary.count('observer_release_response')
    (folder/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
