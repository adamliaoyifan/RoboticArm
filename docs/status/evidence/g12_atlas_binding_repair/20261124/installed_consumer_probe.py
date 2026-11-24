"""Real installed launch composition and prepare owner; no Prepare or motion RPC."""
import importlib.util,json,threading,time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters,SetParameters
from rcl_interfaces.msg import Parameter as WireParameter,ParameterValue
from rclpy.executors import MultiThreadedExecutor
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters
from ament_index_python.packages import get_package_share_directory
from luggage_gazebo.operation_launch import operation_composition
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.atlas_activation import require_activation,STATUS_PARAMETER
from carry_replay_inputs import BASE,OLD,NEW,PREFIX,sha

def main():
    folder=BASE/'installed_consumer03';folder.mkdir(exist_ok=False)
    cfg=json.loads((OLD/'runtime/launch.json').read_text())['resolved']
    cfg={key:value.replace(str(PREFIX),str(NEW)) if isinstance(value,str) else value for key,value in cfg.items()}
    cfg['operation_run_dir']=str(folder/'runtime');cfg['operation_atlas_mode']='required'
    path=Path(get_package_share_directory('luggage_gazebo'))/'launch/sim_world.launch.py'
    spec=importlib.util.spec_from_file_location('installed_sim_world',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    args=['use_gz_sim:=true','hardware_plugin:=gz_ros2_control/GazeboSimSystem']+module._initial_joint_xacro_args(cfg)
    modelpath=Path(get_package_share_directory('luggage_description'))/'urdf/elfin_s20_with_camera.urdf.xacro'
    xml,_=expand_and_patch(str(modelpath),config_path=cfg['scene_tf_config'],xacro_args=args)
    srdf=module._gazebo_semantic_description()['robot_description_semantic']
    began=time.monotonic();nodes,manifest=operation_composition(cfg,xml,srdf)
    composition_s=time.monotonic()-began
    manifest=json.loads((folder/'runtime/launch.json').read_text())
    action=next(n for n in nodes if n.node_executable=='joint_operation_prepare_node.py')
    groups=evaluate_parameters(LaunchContext(),action._Node__parameters)
    params={key:value for group in groups for key,value in group.items()};params['use_sim_time']=False
    params['successful_path_cache_directory']=''
    (folder/'prepare_parameters.json').write_text(json.dumps(params,indent=2))
    context=rclpy.context.Context();rclpy.init(context=context,domain_id=177)
    executor=MultiThreadedExecutor(num_threads=2,context=context);owner=None;clientnode=None;worker=None
    try:
        began=time.monotonic();owner=JointOperationPrepareNode(context=context,parameter_overrides=[Parameter(k,value=v) for k,v in params.items()]);owner_s=time.monotonic()-began
        clientnode=rclpy.create_node('installed_atlas_activation_control',context=context)
        executor.add_node(owner);executor.add_node(clientnode);worker=threading.Thread(target=executor.spin,daemon=True);worker.start()
        client=clientnode.create_client(GetParameters,'/joint_operation_prepare/get_parameters')
        assert client.wait_for_service(timeout_sec=5.)
        def call(port,request):
            future=port.call_async(request);event=threading.Event();future.add_done_callback(lambda _:event.set());assert event.wait(5.)
            return future.result()
        response=call(client,GetParameters.Request(names=[STATUS_PARAMETER]));status=json.loads(response.values[0].string_value)
        require_activation(status,expected_mode='required',model_sha256=manifest['model_sha256'],artifact_sha256=manifest['operation_atlas']['artifact_sha256'])
        reader=owner.preparation.atlas.reader
        assert reader is owner.preparation.planner.aperture_router.atlas and reader.atlas is not None
        setter=clientnode.create_client(SetParameters,'/joint_operation_prepare/set_parameters');assert setter.wait_for_service(timeout_sec=5.)
        change=WireParameter(name=STATUS_PARAMETER,value=ParameterValue(type=4,string_value='{}'))
        denial=call(setter,SetParameters.Request(parameters=[change]));assert not denial.results[0].successful
        output=dict(passed=True,model_sha256=manifest['model_sha256'],actual_consumer_status=status,
            raw_prepare_calls=0,motion_calls=0,actual_reader_router_hints_same=True,status_rpc_readonly=True,
            installed_launch_path=str(path),xacro_args=args,composition_s=composition_s,owner_init_s=owner_s)
        with (folder/'summary.json').open('x') as f:json.dump(output,f,indent=2)
        print(json.dumps(output))
    finally:
        executor.shutdown(timeout_sec=2.)
        if worker:worker.join(timeout=2.)
        if clientnode:clientnode.destroy_node()
        if owner:owner.destroy_node()
        context.shutdown()
if __name__=='__main__':main()
