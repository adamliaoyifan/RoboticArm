"""Installed launch configuration through the actual offline O owner."""
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml

from luggage_mapping.observer import ObserverConfiguration
from luggage_sim_runtime.operation_launch import operation_owner


def test_installed_sim_structure_only_for_registered_instance(tmp_path):
    share = Path(get_package_share_directory('luggage_description'))/'config'
    settings = dict(scene_tf_config=str(share/'scene_tf_deploy_update.yaml'), cargo_map_resolution_m='.02')
    owner = operation_owner(settings, tmp_path, None)
    adapter = ObserverConfiguration.load(owner.geometry_file, owner.observer_config_file)
    path = Path(owner.observer_config_file)
    projection = json.loads((path.parent/yaml.safe_load(path.read_bytes())['structure_file']).read_bytes())
    assert adapter.structure_model_sha256 == projection['model_sha256']
    assert projection['container_instance_id'] == 'airport_container_real'
    commands = tmp_path/'commands.yaml'
    commands.write_text(yaml.safe_dump([
        dict(op='integrate', sensor_id='lidar', optical_frame='lidar', observation_id='ray',
             geometry_hash=projection['geometry_hash'], epoch=1, stamp_ns=100, clock_domain='ros',
             lidar_xyz=True, points_m=[[.3,0,0]],
             transform=dict(rotation=[1,0,0,0,1,0,0,0,1], translation=[-.4,0.,1.], stamp_ns=100)),
        dict(op='acquire', now_ns=100),
        dict(op='cells', begin=[0,69,25], end=[1,72,26]),
        dict(op='cells', begin=[73,46,25], end=[75,49,26])]))
    output = tmp_path/'response.yaml'
    cli = Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/observer_cli'
    subprocess.run([str(cli), '--geometry', owner.geometry_file,
                    '--config', owner.observer_config_file, '--commands', str(commands),
                    '--out', str(output)], check=True, timeout=15)
    rows = yaml.safe_load(output.read_bytes())
    assert rows[1]['identity']['config_digest'] == adapter.config_digest
    for row, count in zip(rows[2:], [3,6]):
        assert [(v['state'], v['evidence_source']) for v in row['data']['cells']] == [
            ('occupied', 'structure')]*count

    site = operation_owner(dict(settings, scene_tf_config=str(share/'scene_tf_site_20261210.yaml')), tmp_path, None)
    assert not ObserverConfiguration.load(site.geometry_file, site.observer_config_file).structure_model_sha256
    assert not operation_owner(dict(settings, occupancy_backend='grid_g'), tmp_path, None).observer_config_file
