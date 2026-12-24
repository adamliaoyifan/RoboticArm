import pytest


@pytest.mark.parametrize('sources', ['rgbd', 'lidar', 'rgbd_lidar'])
def test_standalone_map_launch_resolves_shared_frontend(monkeypatch, sources):
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext
    path=Path(__file__).resolve().parents[1]/'launch/map_observer.launch.py'
    spec=importlib.util.spec_from_file_location('standalone_map', path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    context=LaunchContext()
    context.launch_configurations.update(module.DEFAULTS, sources=sources,
        observer_geometry_file='/geometry.yaml', observer_config_file='/observer.yaml',
        robot_description='<robot/>', robot_description_semantic='<robot/>')
    nodes=module._nodes(context)
    assert len(nodes)==(2 if sources=='lidar' else 3)
    owner=nodes[0]['parameters'][0]
    assert owner['ingress_queue_capacity']==owner['worker_queue_capacity']==8
    frontend=nodes[1]['parameters'][0]
    assert frontend['direct_lidar_admission'] and frontend['deskew_enabled']
    assert frontend['point_timestamp_unit']=='ns'
