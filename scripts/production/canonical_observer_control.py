"""Installed ROS wire control for O-owned cargo transitions; no simulator/robot.

Synthetic optical rays establish known-free cells. Actual service publication,
lease capture and consumer checks then exercise the new geometry protocol.
Every request/response is retained once by hash before process teardown.
"""
import argparse
from dataclasses import replace
import gzip
import hashlib
import json
import os
from pathlib import Path
from workspace_layout import production_path
import signal
import subprocess
import threading
import time
import traceback


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--geometry',type=Path,required=True)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--domain',type=int,required=True)
    args=parser.parse_args()
    if not 180<=args.domain<=225:parser.error('dedicated offline domain required')
    args.evidence.mkdir(parents=True,exist_ok=False)
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.serialization import serialize_message
    from ament_index_python.packages import get_package_prefix
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    from uld_occ_observer.srv import IntegrateObservation,GetSnapshot,ReadCargoGeometry,ReleaseSnapshot
    from luggage_mapping.observer import ObserverConfiguration,ObserverSnapshotPort
    from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
    from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
    from luggage_description.payload_geometry.phase_geometry import carried_geometry,PlacedGeometry
    from luggage_packing.placement_volume_query import KnownFreeVolume,evidence_from_volume
    import numpy as np
    root=Path(__file__).resolve().parents[2]
    executable=Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_node'
    if not executable.resolve().is_relative_to(production_path(root, 'install')):
        raise ValueError('CURRENT_INSTALLED_NATIVE_OWNER_REQUIRED')
    configuration=ObserverConfiguration.load(str(args.geometry),str(args.config))
    report=dict(schema='canonical-observer-wire-control-v1',domain=args.domain,
        scope='Synthetic ray / actual installed ROS service control; no physical settled qualification',
        passed=False,checks=[],errors=[],boundaries=[],executable=str(executable),
        executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
        inputs={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (args.geometry,args.config)})
    payloads=args.evidence/'payloads';payloads.mkdir()
    def write():
        (args.evidence/'manifest.json').write_text(json.dumps(report,indent=2)+'\n')
    lock=threading.Lock()
    def retain(name,value):
        raw=serialize_message(value);digest=hashlib.sha256(raw).hexdigest()
        with lock:
            path=payloads/(digest+'.cdr.gz')
            if not path.exists():path.write_bytes(gzip.compress(raw,mtime=0))
            report['boundaries'].append(dict(name=name,sha256=digest,bytes=len(raw),monotonic_ns=time.monotonic_ns()))
    def check(name,condition):
        report['checks'].append(dict(name=name,passed=bool(condition)))
        if not condition:raise AssertionError(name)
    process=None;executor=None;spin=None;node=None;log=None
    write();rclpy.init(domain_id=args.domain)
    try:
        node=rclpy.create_node('canonical_observer_wire_control')
        executor=SingleThreadedExecutor();executor.add_node(node)
        spin=threading.Thread(target=executor.spin,daemon=True);spin.start()
        log=(args.evidence/'observer.log').open('w')
        command=[str(executable),'--ros-args','-p','geometry_file:='+str(args.geometry),
                 '-p','config_file:='+str(args.config),'-p','input_mode:=service']
        report['command']=command
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,
                                 env=dict(os.environ,ROS_DOMAIN_ID=str(args.domain)))
        def call(client,request,deadline,stage,**kwargs):
            if not client.wait_for_service(timeout_sec=max(0.,deadline-time.monotonic())):
                raise TimeoutError(stage+':service')
            retain(stage+'_request',request)
            future=client.call_async(request);event=threading.Event()
            future.add_done_callback(lambda _:event.set())
            if not event.wait(max(0.,deadline-time.monotonic())):
                raise TimeoutError(stage+':response')
            result=future.result();retain(stage+'_response',result)
            return result
        clients={name:node.create_client(service,'/uld_occ_observer/'+name) for name,service in (
            ('integrate_observation',IntegrateObservation),('get_snapshot',GetSnapshot),
            ('read_cargo_geometry',ReadCargoGeometry),('release_snapshot',ReleaseSnapshot))}
        port=ObserverSnapshotPort(node,configuration=configuration,call=call,
            max_age_ms=60000,recorder=retain,canonical_geometry=True)
        descriptor=configuration.descriptor();floor=descriptor['floor_z']
        def integrate(index):
            stamp=node.get_clock().now().to_msg()
            request=IntegrateObservation.Request(sensor_id='wire_control',observation_id=str(index),
                clock_domain='ros',geometry_hash=descriptor['geometry_hash'],epoch=1)
            request.cloud=create_cloud_xyz32(Header(stamp=stamp,frame_id='control_optical'),[(0.,0.,1.)])
            request.uld_from_optical.header=Header(stamp=stamp,frame_id='container_link')
            request.uld_from_optical.child_frame_id='control_optical'
            request.uld_from_optical.transform.translation.x=-.5
            request.uld_from_optical.transform.translation.y=-.025
            request.uld_from_optical.transform.translation.z=floor+.225
            request.uld_from_optical.transform.rotation.y=2**-.5
            request.uld_from_optical.transform.rotation.w=2**-.5
            response=call(clients['integrate_observation'],request,time.monotonic()+20,'integrate')
            check('ray_'+str(index)+'_integrated',response.receipt.status=='INTEGRATED')
        def capture():
            return port.capture(scene_revision='wire-control-scene',request_id='wire-control',
                expected_epoch=1,expected_revision=None,deadline=time.monotonic()+15)
        integrate(1);before=capture()
        lease=call(clients['get_snapshot'],GetSnapshot.Request(expected_epoch=1,max_age_ms=60000),
                   time.monotonic()+10,'old_lease')
        check('old_lease_ok',lease.status=='OK')
        attachment=freeze_geometry((.1,.1,.1),(0.,0.,-.05),(0.,0.,0.,1.),
                                   EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
        phase=carried_geometry(attachment,object_id='joint-operation-placed:'+'a'*64,measurement_id='synthetic-measurement')
        pending=PlacedGeometry(phase.retain_after_release('release_pending'),'container_link',
                               (.025,-.025,floor+.225),(0.,0.,0.,1.))
        first=port.apply_cargo_geometry(before.source,pending,event_id='a'*64+':release_pending',
            expected_previous_digest='',deadline=time.monotonic()+10)
        duplicate=port.apply_cargo_geometry(before.source,pending,event_id='a'*64+':release_pending',
            expected_previous_digest='',deadline=time.monotonic()+10)
        check('duplicate_does_not_advance_revision',first.identity==duplicate.identity)
        old=call(clients['read_cargo_geometry'],ReadCargoGeometry.Request(handle=lease.handle),
                 time.monotonic()+10,'read_old_lease')
        check('pinned_old_lease_has_no_new_authority',old.status=='OK' and not old.geometry_json)
        call(clients['release_snapshot'],ReleaseSnapshot.Request(handle=lease.handle),time.monotonic()+10,'release_old_lease')
        after=capture()
        check('new_lease_has_one_authority',len(after.volume.cargo_geometry_json)==1)
        check('model_projection_has_raw_sensor_provenance',bool(after.volume.cargo_sensor_free_indices))
        check('old_free_projection_only',all(before.volume.states[i]==1 and after.volume.states[i]==2
              and after.volume.evidence_sources[i]==5 for i in after.volume.cargo_sensor_free_indices))
        check('no_model_generated_support',before.surface.record()['surface_z_container']==after.surface.record()['surface_z_container'])
        check('no_forged_observed_revision',before.source.observed_revision==after.source.observed_revision)
        check('exact_cargo_rejects_old_free',KnownFreeVolume(evidence_from_volume(after.volume)).oriented_box(
            pending.nominal_translation,(.001,)*3,np.eye(3))=='volume_occupied')
        retained=replace(pending,geometry=pending.geometry.retain_after_release('placed_retained'))
        port.apply_cargo_geometry(after.source,retained,event_id='a'*64+':placed_retained',
            expected_previous_digest=pending.state_digest(),deadline=time.monotonic()+10)
        # Real receiver refusal matrix: exact requests and replies are retained.
        from uld_occ_observer.srv import ApplyCargoStateV2,ApplyCargoGeometry,InitializeEmpty,ResetObservation
        v2=node.create_client(ApplyCargoStateV2,'/uld_occ_observer/apply_cargo_state_v2')
        old_writer=node.create_client(ApplyCargoGeometry,'/uld_occ_observer/apply_cargo_geometry')
        obsolete=call(old_writer,ApplyCargoGeometry.Request(),time.monotonic()+10,'old_writer')
        check('old_writer_cannot_bypass',obsolete.status=='CARGO_STATE_V2_REQUIRED')
        current=capture()
        def rejected(name,update,previous,expected,epoch=1):
            request=ApplyCargoStateV2.Request(expected_epoch=epoch,
                geometry_hash=current.source.geometry_hash,config_digest=current.source.config_digest,
                event_id='a'*64+':placed_retained',expected_previous_state_digest=previous,
                update_json=json.dumps(update,sort_keys=True,separators=(',',':')))
            response=call(v2,request,time.monotonic()+10,name)
            check(name,response.status==expected)
            check(name+'_no_revision_change',capture().source.map_revision==current.source.map_revision)
        update=retained.update_record('a'*64)
        bad=dict(update,state_digest='f'*64)
        rejected('wrong_state_digest',bad,pending.state_digest(),'CARGO_STATE_DIGEST_MISMATCH')
        bad=dict(update,geometry_json=update['geometry_json'].replace('synthetic-measurement','changed-measurement'))
        rejected('wrong_geometry_digest',bad,pending.state_digest(),'CARGO_GEOMETRY_DIGEST_MISMATCH')
        bad=replace(retained,nominal_translation=(.035,-.025,floor+.225)).update_record('a'*64)
        rejected('replayed_event_changed_pose',bad,pending.state_digest(),'CARGO_EVENT_REPLAY_CONFLICT')
        rejected('wrong_epoch',update,pending.state_digest(),'EPOCH_MISMATCH',epoch=2)
        init=node.create_client(InitializeEmpty,'/uld_occ_observer/initialize_empty')
        initialized=call(init,InitializeEmpty.Request(expected_epoch=1,geometry_hash=current.source.geometry_hash,
            config_digest=current.source.config_digest,declaration_id='late',declared_by='control'),time.monotonic()+10,'late_initialize')
        check('late_initialize_refused',initialized.status=='INITIALIZATION_REQUIRES_UNUSED_MAP')
        reset=node.create_client(ResetObservation,'/uld_occ_observer/reset_observation')
        reset_reply=call(reset,ResetObservation.Request(expected_epoch=1,reset_id='late-reset'),time.monotonic()+10,'active_reset')
        check('active_reset_refused',reset_reply.status=='CARGO_ACTIVE_RESET_REFUSED')
        check('lifecycle_no_revision_change',capture().source.map_revision==current.source.map_revision)
        # A hash-consistent forged qualification is still not owner evidence.
        proof=dict(schema='settled-negative-space-proof-v1',spatial_basis='engineering_assumption',
            spatial_model=dict(error_bound_xyz_m=[.01,.01,.01]),
            origin_container=list(current.volume.origin_container),resolution_m=current.volume.resolution_m,
            dimensions_xyz=list(current.volume.dimensions_xyz),settled_stamp_ns=current.source.last_integrated_stamp_ns,
            qualified_clear_indices=list(current.volume.cargo_sensor_free_indices))
        proof_json=json.dumps(proof,sort_keys=True,separators=(',',':'))
        fake=replace(retained,geometry=replace(retained.geometry,phase='settled',version=4,
            previous_digest=retained.geometry.digest(),collision_dimensions_wdh=(.08,.08,.08),
            qualification_id=hashlib.sha256(proof_json.encode()).hexdigest()))
        request=ApplyCargoStateV2.Request(expected_epoch=1,geometry_hash=current.source.geometry_hash,
            config_digest=current.source.config_digest,event_id='a'*64+':settled',
            expected_previous_state_digest=retained.state_digest(),expected_map_revision=current.source.map_revision,
            update_json=json.dumps(fake.update_record('a'*64)),shrink_proof_json=proof_json)
        refusal=call(v2,request,time.monotonic()+10,'fabricated_shrink_evidence')
        check('hash_consistent_shrink_still_needs_owner_evidence',refusal.status=='CARGO_OWNER_FREE_EVIDENCE_MISSING')
        check('shrink_refusal_retains_owner',capture().source.map_revision==current.source.map_revision)
        legacy=ObserverSnapshotPort(node,configuration=configuration,call=call,
            max_age_ms=60000,recorder=retain,canonical_geometry=False)
        try:
            legacy.capture(scene_revision='wire-control-scene',request_id='legacy-consumer',expected_epoch=1,
                expected_revision=None,deadline=time.monotonic()+15)
        except ValueError as error:
            check('legacy_cannot_drop_cargo_identity',str(error)=='CANONICAL_CARGO_REQUIRES_CANONICAL_CONSUMER')
        else:check('legacy_cannot_drop_cargo_identity',False)
        legacy._await_releases(time.monotonic()+5)
        integrate(2);later=capture()
        check('later_miss_keeps_authority',len(later.volume.cargo_geometry_json)==1
              and PlacedGeometry.from_record(json.loads(later.volume.cargo_geometry_json[0]))==retained)
        check('later_miss_keeps_collision',KnownFreeVolume(evidence_from_volume(later.volume)).oriented_box(
            pending.nominal_translation,(.001,)*3,np.eye(3))=='volume_occupied')
        port._await_releases(time.monotonic()+5)
        report['passed']=True
    except Exception:
        report['errors'].append(traceback.format_exc())
    finally:
        write()  # Preserve all failures before tearing down the owned observer.
        if process is not None and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=5)
        if process is not None:
            report['observer_exit_code']=process.returncode
        if executor is not None:executor.shutdown(timeout_sec=3)
        if spin is not None:spin.join(timeout=3)
        if node is not None:node.destroy_node()
        rclpy.shutdown()
        if log is not None:log.close()
        write()
    print(json.dumps(dict(passed=report['passed'],checks=len(report['checks']),errors=report['errors'])))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
