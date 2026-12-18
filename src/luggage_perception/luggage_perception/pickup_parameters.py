"""Common pickup detector inputs, including deferred ROS launch values."""


def detector_parameters(*, scene, sim_time, semantic, mode, top_surface_mode,
                        publish_domain, cloud_max_age_sec):
    return dict(scene_tf_config=scene, use_sim_time=sim_time, use_semantic=semantic,
                pickup_mode=mode, top_surface_mode=top_surface_mode,
                publish_suction_top_domain=publish_domain,
                depth_topic='/luggage/preprocessed/camera/depth/image',
                cloud_max_age_sec=cloud_max_age_sec, support_mode='auto',
                platform_z='', suitcase_update_timeout_sec=0.0)
