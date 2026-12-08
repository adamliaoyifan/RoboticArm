"""Map-owner launch descriptions shared by hardware and simulation."""


def observer_node_kwargs(owner, *, use_sim_time, sources='rgbd', lidar_frame='livox_frame',
                         ingress_queue_capacity=8, worker_queue_capacity=8):
    if owner.backend != 'observer' or sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('EXPLICIT_OBSERVER_OWNER_AND_SOURCES_REQUIRED')
    return dict(package='uld_occ_observer', executable='observer_node', name='uld_occ_observer',
        output='screen', parameters=[dict(use_sim_time=use_sim_time,geometry_file=owner.geometry_file,
            config_file=owner.observer_config_file,input_mode='subscription',
            cloud_topic='/luggage/observation/optical_points' if sources!='lidar' else '',
            optical_frame='camera_depth_optical_frame' if sources!='lidar' else '',
            lidar_cloud_topic='/luggage/observation/lidar_points' if sources in ('lidar','rgbd_lidar') else '',
            lidar_frame=lidar_frame, ingress_queue_capacity=ingress_queue_capacity,
            worker_queue_capacity=worker_queue_capacity)])


def self_mask_node_kwargs(*, use_sim_time, robot_description, robot_description_semantic,
                          lidar_input_topic='/livox/lidar', lidar_frame='livox_frame',
                          require_settled=False, max_joint_velocity_rad_s=1.5,
                          deskew_enabled=True, self_mask_padding_m=0.02, payload_mask_padding_m=0.040,
                          structure_calibration_file='', structure_geometry_hash='',
                          structure_sensor_mount_id='', structure_frame='container_link'):
    """Direct C++ acquisition frontend; optical input remains the depth adapter output."""
    return dict(package='luggage_perception', executable='observer_self_mask_node',
        name='observer_self_mask', output='screen', parameters=[dict(
            use_sim_time=use_sim_time, robot_description=robot_description,
            robot_description_semantic=robot_description_semantic,
            direct_lidar_admission=True, lidar_input_topic=lidar_input_topic,
            lidar_frame=lidar_frame, require_settled=require_settled,
            max_joint_velocity_rad_s=max_joint_velocity_rad_s, deskew_enabled=deskew_enabled,
            point_timestamp_unit='ns', filter_livox_tag=True, min_range_m=0.1,
            self_mask_padding_m=self_mask_padding_m, payload_mask_padding_m=payload_mask_padding_m,
            require_payload_mask_barrier=True,
            structure_calibration_file=structure_calibration_file,
            structure_geometry_hash=structure_geometry_hash,
            structure_sensor_mount_id=structure_sensor_mount_id, structure_frame=structure_frame)])


def map_observer_nodes(owner, *, use_sim_time, sources='rgbd', ingress_queue_capacity=8,
                       worker_queue_capacity=8, depth_parameters=None, **frontend):
    """Return Node kwargs, keeping launch action construction with the caller."""
    nodes = [observer_node_kwargs(owner, use_sim_time=use_sim_time, sources=sources,
        lidar_frame=frontend.get('lidar_frame', 'livox_frame'),
        ingress_queue_capacity=ingress_queue_capacity, worker_queue_capacity=worker_queue_capacity),
        self_mask_node_kwargs(use_sim_time=use_sim_time, **frontend)]
    if sources != 'lidar':
        nodes.append(dict(package='luggage_perception', executable='observer_depth_node.py',
            name='observer_depth', output='screen',
            parameters=[dict(use_sim_time=use_sim_time, **(depth_parameters or {}))],
            remappings=[('/luggage/observation/optical_points',
                         '/luggage/observation/optical_points_unmasked')]))
    return nodes
