from pathlib import Path

import pytest


@pytest.mark.parametrize('backend',['observer','grid_g'])
def test_owned_runner_forwards_explicit_backend(backend):
    import importlib.util
    path=Path(__file__).resolve().parents[3]/'scripts/production/simulation.py'
    spec=importlib.util.spec_from_file_location('selected_map_runner',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    command=module.simulation_launch_command('/profile','/run','/deps',backend)
    assert command==['ros2','launch','luggage_gazebo','sim_world.launch.py',
        'profile_config:=/profile','operation_run_dir:=/run','semantic_pydeps_dir:=/deps',
        'occupancy_backend:='+backend]
    with pytest.raises(ValueError):module.simulation_launch_command('/profile','/run','/deps','other')
