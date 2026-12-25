"""Current production G ComputePlacementV2 over actual ROS services, no legacy tree.

Analytical measured rays exercise map integration and candidate computation. This
is an interface witness, not sensor accuracy or a complete robot-motion baseline.
"""
from pathlib import Path
import json
import os
import threading
import time

import numpy as np
import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy,QoSProfile,ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_msgs.srv import ComputePlacementV2
from luggage_perception.cargo_volume_mapper import CargoVolumeMapper
from luggage_perception.cargo_map_query_service import MapQueryService
from luggage_perception.occupancy_map_store import OccupancyMapStore,MapUpdate,UpdateKind
from test_placement_grid_g_snapshot_compute import load_node_module


@pytest.mark.parametrize('resolution,query_graph',[(.05,True),(.05,False),(.01,True)],
    ids=['observed_positive','missing_query','native_1cm_positive'])
def test_current_g_compute_placement_service(resolution,query_graph,tmp_path):
    base=Path(os.environ.get('G_COMPUTE_NATIVE_EVIDENCE',str(tmp_path)))
    case_name=('native_1cm' if resolution==.01 else 'positive') if query_graph else 'missing_query'
    folder=base/case_name;folder.mkdir(parents=True,exist_ok=False)
    root=Path(os.environ.get('G_COMPUTE_WORKSPACE',Path(__file__).resolve().parents[3]))
    scene=root/'src/luggage_description/config/scene_tf_deploy_update.yaml'
    manifest=dict(capture_complete=False,worker_joined=False,query_graph=query_graph,
        resolution_m=resolution,workload='analytical observed rays on current deploy hull',
        camera_accuracy_evaluated=False,robot_motion_evaluated=False)
    (folder/'scene.yaml').write_bytes(scene.read_bytes())
    rclpy.init()
    owner=Node('g_compute_fixture');client_node=Node('g_compute_request')
    parameters=dict(scene_tf_config=str(scene),frame_scene_revision='compute-native-scene',
        volume_evidence_source='grid_g',validity_backend='grid_g',validity_topic='/cargo_map/validity',
        validity_status_service='/cargo_map/get_validity',floor_prior_resolution=resolution,
        atlas_enabled=False,volume_service_timeout_s=2. if query_graph else .1,
        # This finite fixture stops all sensor writes before the two read-only
        # captures. Retain exact version checks without claiming fresh sensing.
        map_static_environment=True)
    planner=None;worker=None;store=None;failure=None
    executor=MultiThreadedExecutor(num_threads=4)
    counter=[];lock=threading.Lock()
    def record(label,message):
        with lock:i=len(counter);counter.append(label)
        (folder/('%03d_%s.cdr'%(i,label))).write_bytes(serialize_message(message))
    class RecordedService(MapQueryService):
        def _execute(self,request,response,operation,**kwargs):
            record(type(request).__name__+'_request',request)
            result=super()._execute(request,response,operation,**kwargs)
            record(type(result).__name__+'_response',result)
            return result
    try:
        planner=load_node_module()['PlacementPlannerNode'](
            parameter_overrides=[Parameter(k,value=v) for k,v in parameters.items()])
        manifest['resolved_age_ms']=planner.get_parameter('volume_max_age_ms').value
        d=descriptor_from_scene_config(load_scene_tf_config(str(scene))).descriptor()
        floor=d['floor_z'];height=d['ceiling_z']-floor
        mapper=CargoVolumeMapper((d['length'],d['width'],height),(0.,0.,floor+height/2),0.,resolution,geometry_descriptor=d)
        store=OccupancyMapStore(mapper,clock_ns=lambda:owner.get_clock().now().nanoseconds,
            epoch='00000000000000000000000000000054')
        # Multiple returns on a flat observed patch; owner raycast and fusion
        # alone determine free/occupied/unknown. No direct grid mutation.
        # Native 1cm coverage needs denser actual rays to authorize a complete
        # footprint. Preserve the original coarse positive as a separate case.
        coordinates=np.linspace(-.2,.2,81) if resolution==.01 else np.linspace(-.4,.4,33)
        points=[(float(x),float(y),floor+.001) for x in coordinates for y in coordinates]
        origin=(0.,0.,floor+.6)
        manifest['input']=dict(points_container=points,ray_origin_container=origin)
        for i in range(3):
            stamp=owner.get_clock().now().nanoseconds
            result=store.apply_update(MapUpdate(operation_id='measured-%d'%i,kind=UpdateKind.INTEGRATE_VIEW,
                geometry_hash=mapper.geometry_hash,settled=True,schema_version=1,points=points,origin=origin,
                stamp_key=(stamp//10**9,stamp%10**9),acquisition_stamp_ns=stamp))
            assert result.accepted,repr(result)
        manifest['validity']=store.lifecycle.record.as_dict()
        if query_graph:RecordedService(owner,store,ReentrantCallbackGroup())
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        valid=owner.create_publisher(String,'/cargo_map/validity',qos)
        valid.publish(String(data=store.lifecycle.record.as_json()))
        joints=owner.create_publisher(JointState,'/joint_states',10)
        def publish_robot():
            msg=JointState();msg.header.stamp=owner.get_clock().now().to_msg()
            msg.name=['joint%d'%i for i in range(1,7)];msg.position=[0.]*6;joints.publish(msg)
        owner.create_timer(.02,publish_robot)
        dumps=[]
        owner.create_subscription(String,'/placement_planner/last_result',lambda m:dumps.append(m.data),qos)
        for node in (owner,planner,client_node):executor.add_node(node)
        worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
        client=client_node.create_client(ComputePlacementV2,'/placement_planner/compute_placement_v2')
        assert client.wait_for_service(timeout_sec=5.)
        end=time.monotonic()+5.
        while time.monotonic()<end:
            if planner._validity_seen and planner._admission.robot_state:break
            time.sleep(.01)
        assert planner._validity_seen
        time.sleep(.03)
        request=ComputePlacementV2.Request(box_wdh=[.03,.03,.03],height_measured=True,
            geometry_hash=d['geometry_hash'],expected_map_revision=store.identity.revision,max_candidates=4)
        if query_graph:
            # Current V2 callers pin both a measured grasp geometry and the
            # owner's actual snapshot. A bare dimension tuple is no longer a
            # valid request; obtain the source through the real read port.
            from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
            from luggage_description.payload_geometry.payload_envelope import EnvelopeLimits
            from luggage_description.payload_geometry.transport import geometry_to_message
            from luggage_mapping.source import map_source_to_message
            planner._compute_inputs()
            request.map_source=map_source_to_message(planner._compute_source)
            request.geometry=geometry_to_message(freeze_geometry((.03,.03,.03),
                (0.,0.,.015),(1.,0.,0.,0.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.)))
        record('ComputePlacementV2_request',request)
        start=time.monotonic();future=client.call_async(request);done=threading.Event()
        future.add_done_callback(lambda _:done.set());assert done.wait(25.)
        response=future.result();record('ComputePlacementV2_response',response)
        manifest['result']=dict(success=response.success,reason_code=response.reason_code,
            message=response.message,candidates=len(response.candidates),elapsed_s=time.monotonic()-start,
            resulting_map_revision=response.resulting_map_revision)
        (folder/'last_result.jsonl').write_text('\n'.join(dumps)+'\n')
        if query_graph:
            assert response.success,response.message
            assert len(response.candidates)>0
            assert response.resulting_map_revision==store.identity.revision
            assert planner._placement_snapshot_port is not None
            planner._placement_snapshot_port._await_releases(time.monotonic()+3.)
            assert store._query_registry.resource_summary()['sessions']==0
        else:
            assert not response.success
            assert response.reason_code=='GRID_G_SNAPSHOT_UNAVAILABLE'
            assert 'service missing' in response.message
        manifest['capture_complete']=True
    except BaseException as error:
        failure=error
        import traceback
        manifest['failure']=dict(type=type(error).__name__,message=str(error),traceback=traceback.format_exc())
    finally:
        if planner is not None and getattr(planner,'_placement_snapshot_port',None) is not None:
            planner._placement_snapshot_port._await_releases(time.monotonic()+3.)
        if store:manifest['resources']=dict(store._query_registry.resource_summary())
        if worker:
            executor.shutdown(timeout_sec=3.);worker.join(timeout=3.);manifest['worker_joined']=not worker.is_alive()
        for node in (planner,owner,client_node):
            if node is not None:node.destroy_node()
        rclpy.shutdown()
        (folder/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    if failure:raise failure
    assert manifest['worker_joined']
