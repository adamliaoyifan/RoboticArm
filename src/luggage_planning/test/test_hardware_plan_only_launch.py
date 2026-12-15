"""Evaluate real launch callbacks and conditions without starting a process."""
import importlib.util
from pathlib import Path
from launch import LaunchContext
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
import pytest


def launch_module():
    from ament_index_python.packages import get_package_share_directory
    path=Path(get_package_share_directory('luggage_planning'))/'launch/hardware_pick.launch.py'
    spec=importlib.util.spec_from_file_location('hardware_plan_only_launch',path)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('enabled',[False,True])
def test_executor_package_resolves_only_for_enabled_include(monkeypatch,enabled):
    from launch.actions import IncludeLaunchDescription
    from launch_ros.substitutions import FindPackageShare
    from ament_index_python.packages import PackageNotFoundError
    module=launch_module()
    original=FindPackageShare.perform
    looked_up=[]
    def resolve(self,context):
        # A missing optional executor must not affect construction or a disabled
        # launch path. Keep all other installed-package resolution real.
        package=''.join(part.perform(context) for part in self.package)
        if package=='elfin_trajectory_executor':
            looked_up.append(package)
            raise PackageNotFoundError(package)
        return original(self,context)
    monkeypatch.setattr(FindPackageShare,'perform',resolve)
    description=module.generate_launch_description()
    context=LaunchContext()
    context.launch_configurations['start_executor']='true' if enabled else 'false'
    include=next(action for action in description.entities
                 if isinstance(action,IncludeLaunchDescription)
                 and 'elfin_trajectory_executor' in action.launch_description_source.location)
    assert not looked_up
    assert include.condition.evaluate(context) is enabled
    if enabled:
        with pytest.raises(PackageNotFoundError):
            include.launch_description_source.get_launch_description(context)
        assert looked_up==['elfin_trajectory_executor']


@pytest.mark.parametrize('plan_only,executor_enabled,backend,execute', [
    ('true',False,'stub',False),('false',True,'hardware',True)])
def test_plan_only_gates_actual_node_parameters_and_executor_include(
        monkeypatch,plan_only,executor_enabled,backend,execute):
    module=launch_module()
    context=LaunchContext()
    context.launch_configurations.update(dict(plan_only=plan_only,start_executor='true',
        start_planning='true',use_moveit='true',frame_runtime='false',
        scene_tf_config='/offline/scene.yaml'))
    for action in module._execution_gate(context):
        action.execute(context)
    condition=IfCondition(LaunchConfiguration('start_executor'))
    assert condition.evaluate(context) is executor_enabled
    # Capture the resolved arguments passed to Node by production callbacks.
    monkeypatch.setattr(module,'Node',lambda **kwargs: kwargs)
    nodes=module._frame_nodes(context)
    vacuum=next(node for node in nodes if node['name']=='vacuum_controller')
    assert vacuum['parameters'][0]['backend']==backend
    move_group=module._move_group(context)[0]
    assert move_group['parameters'][-1]['allow_trajectory_execution'] is execute


def test_external_preview_has_no_moveit_controller_or_execution_actions(monkeypatch):
    module = launch_module()
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(plan_only='true', planning_pipeline='joint_operation',
        map_owner='external', operation_search_mode='canonical', start_planning='true',
        use_moveit='true', scene_tf_config='/offline/scene.yaml')
    params = module._move_group(context)[0]['parameters']
    assert params[-1]['allow_trajectory_execution'] is False
    assert 'moveit_simple_controller_manager' not in params[0]
    assert set(params[0]['disable_capabilities'].split()) == {
        'move_group/MoveGroupExecuteTrajectoryAction', 'move_group/MoveGroupMoveAction'}


@pytest.mark.parametrize('distro,plugin_key', [('humble','planning_plugin'),('jazzy','planning_plugins')])
def test_moveit_configuration_matches_installed_distro(monkeypatch,distro,plugin_key):
    module=launch_module()
    monkeypatch.setenv('ROS_DISTRO',distro)
    monkeypatch.setattr(module,'Node',lambda **kwargs: kwargs)
    context=LaunchContext()
    context.launch_configurations.update(dict(plan_only='true',start_planning='true',
        use_moveit='true',scene_tf_config='/offline/scene.yaml'))
    node=module._move_group(context)[0]
    ompl=node['parameters'][0]['ompl']
    assert plugin_key in ompl
    assert isinstance(ompl[plugin_key],list if distro=='jazzy' else str)
    assert node['parameters'][-1]['allow_trajectory_execution'] is False


def test_explicit_manifest_is_passed_to_strict_profile_gate(monkeypatch):
    from luggage_planning.deploy import deploy_profile
    module=launch_module()
    captured=[]
    def resolve(scene, atlas, **kwargs):
        captured.append((scene,atlas,kwargs))
        return dict(scene_tf_path=scene,atlas_runtime_config=atlas)
    monkeypatch.setattr(deploy_profile,'resolve_deploy_profile',resolve)
    context=LaunchContext()
    context.launch_configurations.update(dict(scene_tf_config='/frozen/scene.yaml',
        atlas_runtime_config='/frozen/atlas.yaml',deploy_asset_manifest='/frozen/manifest.yaml',
        start_planning='true'))
    module._deploy_profile_gate(context)
    assert captured == [('/frozen/scene.yaml','/frozen/atlas.yaml',
                        dict(manifest_arg='/frozen/manifest.yaml',check_atlas=True))]


@pytest.mark.parametrize('backend', ['observer','grid_g'])
@pytest.mark.parametrize('enabled_by', ['start_placement','start_placement_prior'])
@pytest.mark.parametrize('value', ['true','1','invalid'])
def test_independent_place_refuses_before_any_node(backend, enabled_by, value):
    module=launch_module()
    context=LaunchContext()
    context.launch_configurations.update({enabled_by:value,'occupancy_backend':backend,
                                          'planning_pipeline':'isolated_pick'})
    with pytest.raises(ValueError, match='LEGACY_SEGMENTED_ROUTING_RETIRED'):
        module._pipeline_gate(context)


def test_certifier_receives_exact_planning_model(monkeypatch):
    module=launch_module()
    context=LaunchContext()
    context.launch_configurations['start_planning']='true'
    monkeypatch.setattr(module,'Node',lambda **kwargs: kwargs)
    monkeypatch.setattr(module,'_robot_description',lambda scene: {'robot_description':'exact-urdf'})
    monkeypatch.setattr(module,'_semantic_srdf',lambda: {'robot_description_semantic':'exact-srdf'})
    node=module._certification_nodes(context)[0]
    assert node['executable']=='validate_route_node'
    assert node['parameters'][:3]==[{'robot_description':'exact-urdf'},
        {'robot_description_semantic':'exact-srdf'},{'use_sim_time':False}]
    assert node['parameters'][3]['robot_description_kinematics']['elfin_arm']['kinematics_solver']
    context.launch_configurations['start_planning']='false'
    assert module._certification_nodes(context)==[]


@pytest.mark.parametrize('change, strict', [
    ({}, False), ({'plan_only': 'false'}, True), ({'map_owner': 'local'}, True),
    ({'deploy_asset_manifest': '/site/manifest.yaml'}, True),
    ({'planning_pipeline': 'isolated_pick'}, True), ({'operation_search_mode': 'legacy'}, True),
])
def test_external_canonical_preview_uses_only_its_deployment_assets(monkeypatch, change, strict):
    from luggage_planning.deploy import deploy_profile
    context = LaunchContext()
    context.launch_configurations.update(plan_only='true', planning_pipeline='joint_operation',
        map_owner='external', operation_search_mode='canonical', start_planning='true',
        scene_tf_config='/site/measured.yaml', atlas_runtime_config='/site/atlas.yaml')
    context.launch_configurations.update(change)
    calls = []

    def resolve(scene, atlas, **kwargs):
        calls.append((scene, kwargs['check_atlas']))
        return dict(scene_tf_path=scene, atlas_runtime_config=atlas)

    monkeypatch.setattr(deploy_profile, 'resolve_deploy_profile', resolve)
    launch_module()._deploy_profile_gate(context)
    assert calls == [('/site/measured.yaml', strict)]
