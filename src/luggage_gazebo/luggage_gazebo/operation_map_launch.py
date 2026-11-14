"""One selected map owner and matching whole-operation consumer parameters."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory


def selected_map_backend(config):
    backend = str(config.get('occupancy_backend', 'observer'))
    if backend not in ('observer', 'grid_g'):
        raise ValueError('occupancy_backend must be observer or grid_g')
    return backend


def selected_map_nodes(owner, *, scene, revision, sources, lidar_frame):
    """Return owner Node kwargs and placement parameters; common sensors stay upstream."""
    if sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('UNSUPPORTED_OPERATION_O_SOURCES')
    if owner.backend == 'observer':
        node = dict(package='uld_occ_observer', executable='observer_node', name='uld_occ_observer',
            output='screen', parameters=[dict(use_sim_time=True, geometry_file=owner.geometry_file,
                config_file=owner.observer_config_file, input_mode='subscription',
                cloud_topic='/luggage/observation/optical_points' if sources != 'lidar' else '',
                optical_frame='camera_depth_optical_frame' if sources != 'lidar' else '',
                lidar_cloud_topic='/luggage/observation/lidar_points' if sources in ('lidar', 'rgbd_lidar') else '',
                lidar_frame=lidar_frame)])
        placement = dict(volume_evidence_source='observer', validity_backend='observer_o',
            validity_topic='/uld_occ_observer/validity', validity_status_service='/uld_occ_observer/get_validity',
            volume_observer_geometry_file=owner.geometry_file,
            volume_observer_config_file=owner.observer_config_file)
    elif owner.backend == 'grid_g':
        # Both owners use the same configured optical depth policy. These are
        # optical Z bounds, never LiDAR range limits or geometry-derived guesses.
        path = Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'
        optical = yaml.safe_load(path.read_text())
        node = dict(package='luggage_perception', executable='cargo_volume_mapper_node.py',
            name='cargo_volume_mapper', output='screen', parameters=[dict(
                use_sim_time=True, scene_tf_config=scene, frame_scene_revision=revision,
                resolution=owner.resolution_m, require_confirmed_map=True,
                require_initial_declaration=True,
                physical_optical_topic='/luggage/observation/optical_points' if sources != 'lidar' else '',
                physical_optical_frame='camera_depth_optical_frame',
                physical_lidar_topic='/luggage/observation/lidar_points' if sources in ('lidar', 'rgbd_lidar') else '',
                physical_lidar_frame=lidar_frame,
                physical_range_min_m=float(optical['depth_z_min_m']),
                physical_range_max_m=float(optical['depth_z_max_m']))])
        placement = dict(volume_evidence_source='grid_g', validity_backend='grid_g',
            validity_topic='/luggage/cargo_map/validity', validity_status_service='/cargo_map/get_validity',
            volume_grid_g_cells=True)
    else:
        raise ValueError('occupancy_backend must be observer or grid_g')
    placement['map_static_environment'] = True
    placement['floor_prior_resolution'] = owner.resolution_m
    return node, placement
