"""Behavioural policy controls; service/CAD controls are archived separately."""
import copy
import itertools

import pytest
from moveit_msgs.msg import AllowedCollisionMatrix, PlanningScene
from luggage_planning.joint_operation.tool_arm_acm_policy import (
    TOOL_COLLISION_LINKS, MOVING_ARM_COLLISION_LINKS,
    validate_tool_arm_acm, derive_corrected_scene_acm,
)
from luggage_planning.motion.planning_scene_client import set_acm_pair, DEFAULT_TOUCH_LINKS


@pytest.mark.parametrize('tool,arm', itertools.product(TOOL_COLLISION_LINKS, MOVING_ARM_COLLISION_LINKS))
def test_each_required_pair_refuses_explicit_permission(tool, arm):
    acm = AllowedCollisionMatrix()
    set_acm_pair(acm, tool, arm, True)
    original = copy.deepcopy(acm)
    with pytest.raises(ValueError, match=f'TOOL_ARM_ACM_EXEMPTION_FORBIDDEN:{tool}/{arm}'):
        validate_tool_arm_acm(acm)
    assert acm == original
    set_acm_pair(acm, tool, arm, False)
    validate_tool_arm_acm(acm)


@pytest.mark.parametrize('link', TOOL_COLLISION_LINKS + MOVING_ARM_COLLISION_LINKS)
def test_default_requires_explicit_overrides(link):
    scene = PlanningScene()
    scene.allowed_collision_matrix.default_entry_names = [link]
    scene.allowed_collision_matrix.default_entry_values = [True]
    before = copy.deepcopy(scene)
    with pytest.raises(ValueError, match='TOOL_ARM_ACM_EXEMPTION_FORBIDDEN'):
        validate_tool_arm_acm(scene.allowed_collision_matrix)
    corrected = derive_corrected_scene_acm(scene)
    assert scene == before and corrected is not scene
    validate_tool_arm_acm(corrected.allowed_collision_matrix)
    corrected.name = 'derived-new-identity'
    assert scene.name != corrected.name


def test_offline_copy_preserves_non_target_permissions_and_no_alias():
    scene = PlanningScene()
    acm = scene.allowed_collision_matrix
    acm.default_entry_names = ['camera_link']
    acm.default_entry_values = [True]
    set_acm_pair(acm, 'cargo', 'wall', True)
    original = copy.deepcopy(scene)
    corrected = derive_corrected_scene_acm(scene)
    matrix = corrected.allowed_collision_matrix
    indices = {name: i for i, name in enumerate(matrix.entry_names)}
    assert matrix.entry_values[indices['camera_link']].enabled[indices['cargo']]
    assert matrix.entry_values[indices['cargo']].enabled[indices['wall']]
    matrix.entry_values[indices['cargo']].enabled[indices['wall']] = False
    assert scene == original


def test_asymmetric_permission_refused():
    acm = AllowedCollisionMatrix()
    set_acm_pair(acm, 'suction_panel', 'elfin_link3', False)
    acm.entry_values[1].enabled[0] = True
    with pytest.raises(ValueError, match='TOOL_ARM_ACM_EXEMPTION_FORBIDDEN'):
        validate_tool_arm_acm(acm)


def test_python_phase_and_postprocess_boundaries_refuse_default(tmp_path):
    from luggage_planning.joint_operation.scenes import _validate_payload_contacts
    from luggage_planning.trajectory_postprocess.scene_bridge import export_scene
    scene = PlanningScene()
    scene.allowed_collision_matrix.default_entry_names = ['suction_panel']
    scene.allowed_collision_matrix.default_entry_values = [True]
    with pytest.raises(ValueError, match='TOOL_ARM_ACM_EXEMPTION_FORBIDDEN'):
        _validate_payload_contacts(scene.allowed_collision_matrix, 'pickup_box')
    with pytest.raises(ValueError, match='TOOL_ARM_ACM_EXEMPTION_FORBIDDEN'):
        export_scene('<robot name="test"/>', '<robot name="test"/>', scene, tmp_path)


def test_touch_links_are_only_the_suction_interface():
    assert DEFAULT_TOUCH_LINKS == ('suction_panel', 'suction_contact_frame')
    assert not set(DEFAULT_TOUCH_LINKS) & {'elfin_link5', 'elfin_link6', 'camera_link', 'mid360_mount_frame'}
