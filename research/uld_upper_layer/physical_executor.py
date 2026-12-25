"""Offline verification of certified stage order and recorded initial state."""
import numpy as np

from execution_monitor import pose_error


STAGES=('pick_pre','pick_contact','pick_lift','invert_and_approach','insert_up',
        'lower_to_support','release_down','withdraw','push_pre','push_contact','push','retreat')


def expected_stages(plan):
    return STAGES[3:] if plan.get('start_attached',False) else STAGES


def validate_execution_start(plan, sample, config, policy, *, attached):
    if not plan.get('valid') or tuple(stage['name'] for stage in plan['stages'])!=expected_stages(plan):
        raise ValueError('COMPLETE_NOMINAL_STAGE_CHAIN_REQUIRED')
    if not all(stage['certificate'].get('valid') for stage in plan['stages']):
        raise ValueError('UNPROVEN_NOMINAL_STAGE')
    if plan.get('start_attached', False) and not attached:
        raise ValueError('CONFIRMED_LIVE_ATTACHMENT_REQUIRED')
    if plan.get('initial_q') is not None:
        error=np.max(np.abs(np.array(plan['initial_q'])-sample.q))
        if error>policy.initial_joint_error_rad:
            raise ValueError('EXECUTION_START_JOINTS_CHANGED')
    if plan.get('initial_box_pose') is not None:
        distance,angle=pose_error(plan['initial_box_pose'],sample.container_T_box)
        if distance>config.contact_tolerance_m or angle>policy.initial_rotation_deg:
            raise ValueError('EXECUTION_START_BOX_CHANGED')
