"""Map-owner launch descriptions shared by hardware and simulation."""


def observer_node_kwargs(owner, *, use_sim_time, sources='rgbd', lidar_frame='livox_frame'):
    if owner.backend != 'observer' or sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('EXPLICIT_OBSERVER_OWNER_AND_SOURCES_REQUIRED')
    return dict(package='uld_occ_observer', executable='observer_node', name='uld_occ_observer',
        output='screen', parameters=[dict(use_sim_time=use_sim_time,geometry_file=owner.geometry_file,
            config_file=owner.observer_config_file,input_mode='subscription',
            cloud_topic='/luggage/observation/optical_points' if sources!='lidar' else '',
            optical_frame='camera_depth_optical_frame' if sources!='lidar' else '',
            lidar_cloud_topic='/luggage/observation/lidar_points' if sources in ('lidar','rgbd_lidar') else '',
            lidar_frame=lidar_frame)])
