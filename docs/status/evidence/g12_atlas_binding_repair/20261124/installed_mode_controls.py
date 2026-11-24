"""Installed production composition/prepare modes; zero Prepare or motion calls."""
import json,os
from pathlib import Path
import rclpy,yaml
from rclpy.parameter import Parameter
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters
from luggage_gazebo.operation_launch import operation_composition
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.atlas_activation import STATUS_PARAMETER,activation_status
from carry_replay_inputs import BASE,NEW

def main():
    folder=BASE/'installed_modes01';folder.mkdir(exist_ok=False)
    prior=BASE/'installed_consumer03/runtime';original=json.loads((prior/'launch.json').read_text())['resolved']
    xml=(prior/'robot.urdf').read_text();srdf=(prior/'robot.srdf').read_text()
    atlas=NEW/'luggage_planning/share/luggage_planning/data/reachability_atlas_deploy_update_gazebo'
    cases=[];context=rclpy.context.Context();rclpy.init(context=context,domain_id=177)
    try:
        for name,mode,kind,expected in [('A2-required-missing','required','missing','ATLAS_REQUIRED_PREFLIGHT_FAILED'),
                ('A3-required-corrupt','required','corrupt','ATLAS_REQUIRED_PREFLIGHT_FAILED'),
                ('A4-optional-fallback','optional','missing',None),('A5-disabled','disabled','missing',None)]:
            case=folder/name;case.mkdir();bundle=case/'atlas';bundle.mkdir()
            for path in atlas.iterdir():
                if path.is_file() and path.name not in ('operation_atlas_qualification.json','operation_atlas_qualification_v2.json'):
                    (bundle/path.name).symlink_to(path)
            if kind=='corrupt':
                (bundle/'operation_atlas_qualification.json').symlink_to(atlas/'operation_atlas_qualification.json')
                record=json.loads((atlas/'operation_atlas_qualification_v2.json').read_text());record['atlas_model_identity']['sha256']='0'*64
                (bundle/'operation_atlas_qualification_v2.json').write_text(json.dumps(record))
            config=case/'atlas.yaml';config.write_text(yaml.safe_dump(dict(enabled=True,atlas_dir=str(bundle),basename='s20_container_collision_aware',hash_policy='strict',payload=dict(policy='auto'))))
            cfg=dict(original,operation_run_dir=str(case/'runtime'),operation_atlas_mode=mode,atlas_runtime_config=str(config))
            try:nodes,_=operation_composition(cfg,xml,srdf)
            except ValueError as error:
                assert expected and expected in str(error)
                result=dict(id=name,passed=True,stage='production_composition',reason=str(error),prepare_created=False,prepare_calls=0)
            else:
                assert expected is None
                action=next(n for n in nodes if n.node_executable=='joint_operation_prepare_node.py')
                groups=evaluate_parameters(LaunchContext(),action._Node__parameters)
                params={key:value for group in groups for key,value in group.items()};params['use_sim_time']=False;params['successful_path_cache_directory']=''
                owner=JointOperationPrepareNode(context=context,parameter_overrides=[Parameter(k,value=v) for k,v in params.items()])
                try:
                    status=json.loads(owner.get_parameter(STATUS_PARAMETER).value)
                    assert status['mode']==mode and status['active'] is False and owner.preparation.atlas is None
                    result=dict(id=name,passed=True,stage='actual_prepare_owner',status=status,prepare_created=True,prepare_calls=0)
                finally:owner.destroy_node()
            cases.append(result)
            with (folder/'controls.jsonl').open('a') as stream:stream.write(json.dumps(result)+'\n')
        # A6 is the post-wiring activation boundary itself, using the real
        # qualified reader from A1. Its driver transport refusal is covered by
        # the four separate installed readiness tests, not claimed as a launch.
        from types import SimpleNamespace as NS
        from carry_replay_inputs import load_inputs
        data=load_inputs();reader=data.reader
        try:activation_status('required',reader,NS(atlas=None),NS(reader=reader),model_sha256=data.model.model_sha256,reason='CONTROL_ROUTER_DISCONNECTED')
        except ValueError as error:
            assert str(error)=='ATLAS_REQUIRED_NOT_ACTIVE:CONTROL_ROUTER_DISCONNECTED'
            cases.append(dict(id='A6-disconnected-post-wiring-boundary',passed=True,stage='real_activation_boundary',reason=str(error),prepare_calls=0,
                scope='Boundary injection plus installed driver negative tests; not a naturally failed launch.'))
        else:raise AssertionError('disconnected reader accepted')
        output=dict(passed=True,controls=cases,prepare_calls=0,motion_calls=0,live=False,A1='installed_consumer03/summary.json')
        with (folder/'summary.json').open('x') as stream:json.dump(output,stream,indent=2)
        print(json.dumps(dict(passed=True,controls=len(cases),prepare_calls=0)))
    finally:context.shutdown()
if __name__=='__main__':main()
