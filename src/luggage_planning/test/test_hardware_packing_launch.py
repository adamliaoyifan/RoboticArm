"""Actual launch composition, evaluated without starting a hardware process."""
import importlib.util
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest

from test_hardware_plan_only_launch import launch_module


def context(tmp_path):
    value=LaunchContext()
    value.launch_configurations.update(dict(planning_pipeline='joint_operation',frame_runtime='false',
        occupancy_backend='observer',start_planning='true',start_placement='false',start_placement_prior='false',
        operation_run_dir=str(tmp_path/'operation'),collision_margin_m='.05',vertical_collision_margin_m='.05',
        scene_tf_config=str(Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'),
        observer_config_file='',plan_only='true'))
    return value


@pytest.mark.parametrize('field,value',[
    ('frame_runtime','true'),('occupancy_backend','grid_g'),('start_placement','true'),
    ('start_placement_prior','true'),('start_planning','false'),('collision_margin_m','nan')])
def test_mixed_profile_refuses_before_producing_any_node(tmp_path,monkeypatch,field,value):
    module=launch_module();ctx=context(tmp_path)
    ctx.launch_configurations[field]=value
    monkeypatch.setattr(module,'Node',lambda **kwargs:pytest.fail('must reject before node creation'))
    with pytest.raises(ValueError):module._pipeline_gate(ctx)
    assert not (tmp_path/'operation').exists()


def test_hardware_packing_composes_one_owner_full_model_and_no_independent_packing_strategy(tmp_path,monkeypatch):
    from luggage_planning.deploy import hardware_packing_launch
    module=launch_module();ctx=context(tmp_path)
    monkeypatch.setattr(hardware_packing_launch,'Node',lambda **kwargs:kwargs)
    assert module._pipeline_gate(ctx)==[]
    nodes=module._frame_nodes(ctx)
    names=[n['name'] for n in nodes]
    assert names.count('motion_planner')==names.count('uld_occ_observer')==1
    assert 'joint_operation_prepare' in names
    assert not {'waypoint_generator','trajectory_selector','cargo_volume_mapper'} & set(names)
    assert module._certification_nodes(ctx)==[]
    common=[n['parameters'][0] for n in nodes if n['package']=='luggage_planning']
    assert len({p['robot_description'] for p in common})==1
    assert len({p['robot_description_semantic'] for p in common})==1
    assert all(p['enable_legacy_interfaces'] is False for p in common)
    runtime=next(n for n in nodes if n['name']=='motion_planner')
    assert runtime['parameters'][-1]['enable_joint_operation'] is True
    vacuum=next(n for n in nodes if n['name']=='vacuum_controller')
    assert vacuum['parameters'][-1]['backend']=='stub'
    receipt=json.loads((tmp_path/'operation/launch.json').read_text())
    assert receipt['startup_authorizes_motion'] is False
    assert receipt['input_sources']==['lidar'] and receipt['initialization']=='external_explicit_event'
    assert receipt['motion_owners']==['motion_planner']


def test_diagnostics_launch_has_no_vacuum_map_or_execution_owner(monkeypatch):
    path=Path(__file__).parents[1]/'launch/planning_diagnostics.launch.py'
    spec=importlib.util.spec_from_file_location('read_only_diagnostics_launch',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'Node',lambda **kwargs:kwargs)
    description=module.generate_launch_description()
    nodes=[item for item in description.entities if isinstance(item,dict)]
    assert not {'vacuum_controller','uld_occ_observer','cargo_volume_mapper'} & {n['name'] for n in nodes}
    params=next(n for n in nodes if n['name']=='planning_diagnostics')['parameters'][-1]
    assert params['diagnostics_only'] is True and params['enable_joint_operation'] is False


@pytest.mark.parametrize('sources', ['rgbd', 'lidar', 'rgbd_lidar'])
def test_hardware_map_sources(tmp_path, monkeypatch, sources):
    from luggage_planning.deploy import hardware_packing_launch as hardware
    from types import SimpleNamespace
    from luggage_planning.joint_operation import certification
    monkeypatch.setattr(certification, 'EndpointModel', lambda *a, **kw: SimpleNamespace(model_sha256='test'))
    monkeypatch.setattr(hardware, 'Node', lambda **kwargs: kwargs)
    nodes = hardware.packing_nodes(scene=context(tmp_path).launch_configurations['scene_tf_config'],
        robot_xml='<robot/>', semantic_xml='<robot/>', kinematics={}, run_dir=str(tmp_path/'direct'),
        observer_config=str(Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'),
        vacuum_backend='stub', collision_margin_m=.02, vertical_collision_margin_m=.02,
        map_sources=sources)
    frontend=next(n for n in nodes if n['executable']=='observer_self_mask_node')['parameters'][0]
    assert frontend['direct_lidar_admission'] is True
    assert frontend['deskew_enabled'] is True and frontend['require_settled'] is False
    assert frontend['self_mask_padding_m']==(.02 if sources!='rgbd' else 0.)
    assert sum(n['executable']=='observer_depth_node.py' for n in nodes)==(sources!='lidar')
    assert not any(n['executable']=='observer_lidar_node.py' for n in nodes)


def test_trial_camera_digest_in_read_only_launch_only(tmp_path, monkeypatch):
    from luggage_planning.deploy import hardware_packing_launch
    monkeypatch.setattr(hardware_packing_launch, 'Node', lambda **kwargs: kwargs)
    module = launch_module()
    ctx = context(tmp_path)
    ctx.launch_configurations.update(preview_profile_sha256='b'*64, map_owner='external')
    ctx.launch_configurations['plan_only'] = 'false'
    with pytest.raises(ValueError, match='G10_REQUIRES_PLAN_ONLY'):
        module._frame_nodes(ctx)
    assert not (tmp_path/'operation').exists()
    ctx.launch_configurations['plan_only'] = 'true'
    module._frame_nodes(ctx)
    receipt = json.loads((tmp_path/'operation/launch.json').read_text())
    assert receipt['profile_sha256'] == 'b'*64
    assert receipt['calibration_scope'] == 'coarse_preview'
    assert receipt['startup_authorizes_motion'] is False


@pytest.mark.parametrize('trigger', ['profile', 'study_run'])
def test_preview_rejected_before_executor_include(tmp_path, monkeypatch, trigger):
    module = launch_module()
    ctx = context(tmp_path)
    values = ctx.launch_configurations
    values.update(plan_only='false', start_executor='true', map_owner='external')
    if trigger == 'profile':
        values.update(preview_profile_sha256='b'*64)
        expected = 'G10_REQUIRES_PLAN_ONLY_EXTERNAL_LIDAR'
    else:
        monkeypatch.setenv('G10_STUDY_RUN', values['operation_run_dir'])
        expected = 'G10_STUDY_PROFILE_REQUIRED'
    with pytest.raises(ValueError, match=expected):
        module._pipeline_gate(ctx)
    assert not (tmp_path/'operation').exists()
