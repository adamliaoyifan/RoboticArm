"""Check the recorded held pose against the original planning request."""
import numpy as np

from execution_monitor import pose_error


def validate_held_start(request,sample,config,policy):
    joint_error=float(np.max(np.abs(np.array(request.start_q)-sample.q)))
    distance,angle=pose_error(request.box.container_T_box,sample.container_T_box)
    if (joint_error>policy.initial_joint_error_rad or distance>config.contact_penetration_m or
            angle>policy.initial_rotation_deg):
        raise ValueError('LIVE_START_CHANGED_DURING_PLANNING')
    return dict(joint_max_error_rad=joint_error,payload_translation_m=distance,payload_rotation_deg=angle)
