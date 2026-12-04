"""Planar-padded measured OBB stays identical across all geometry consumers."""
import math

import numpy as np
import pytest
from rclpy.serialization import serialize_message, deserialize_message
from moveit_msgs.msg import PlanningScene
from luggage_msgs.msg import AttachmentGeometryV2
from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.payload_geometry.phase_geometry import carried_geometry
from luggage_description.payload_geometry.transport import geometry_from_message, geometry_to_message
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_packing.attachment_geometry_adapter import placement_geometry
from test_joint_operation_scenes import baseline, compose
from test_joint_operation_contracts import example_plan


@pytest.mark.parametrize('quaternion', [
    (0., 0., 0., 1.),
    (0., 0., math.sin(math.radians(3)/2), math.cos(math.radians(3)/2)),
    (math.sin(.2), 0., 0., math.cos(.2)),
    (1., 0., 0., 0.),
])
def test_installed_default_preserves_measured_obb_end_to_end(quaternion):
    dimensions, translation = (.55, .4, .25), (.08, -.03, -.125)
    geometry = freeze_geometry(dimensions, translation, quaternion,
                               load_attachment_geometry_policy())
    padded = (.57, .42, .25)
    assert geometry.measured_dimensions_wdh == dimensions
    envelope = geometry.conservative
    assert envelope.dimensions_wdh == pytest.approx(padded)
    assert envelope.t_tcp_box_translation == translation
    assert envelope.t_tcp_box_quaternion_xyzw == quaternion
    wire = serialize_message(geometry_to_message(geometry))
    restored = geometry_from_message(deserialize_message(wire, AttachmentGeometryV2))
    assert restored == geometry
    placement = placement_geometry(restored)
    assert placement.conservative_dimensions_wdh == pytest.approx(padded)
    phase = carried_geometry(restored, object_id='box', measurement_id='measured-1')
    assert phase.collision_dimensions_wdh == pytest.approx(padded)
    assert phase.box_from_collision_translation == pytest.approx((0., 0., 0.), abs=1e-12)
    assert phase.box_from_collision_quaternion_xyzw == pytest.approx((0., 0., 0., 1.), abs=1e-12)
    for name in ('release_pending', 'placed_retained'):
        phase = phase.retain_after_release(name)
        assert phase.collision_dimensions_wdh == pytest.approx(padded)
    snapshots = compose(baseline(), restored)
    plan = example_plan()
    for name in ('pick', 'carry', 'retreat'):
        scene = deserialize_message(snapshots.for_phase(name).scene_cdr, PlanningScene)
        if name == 'carry':
            obj = scene.robot_state.attached_collision_objects[0].object
            expected_xyz, expected_q = translation, quaternion
        else:
            obj = next(o for o in scene.world.collision_objects if o.id == 'pickup_box')
            expected = plan.world_from_pick_box if name == 'pick' else plan.world_from_settled_box
            expected_xyz, expected_q = expected.translation, expected.quaternion_xyzw
        assert tuple(obj.primitives[0].dimensions) == pytest.approx(padded)
        pose = obj.primitive_poses[0]
        assert (pose.position.x, pose.position.y, pose.position.z) == pytest.approx(expected_xyz, abs=1e-12)
        actual_q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        assert abs(np.dot(actual_q, expected_q)) == pytest.approx(1., abs=1e-12)


@pytest.mark.parametrize('dimensions', [(.2,.1,.08), (.55,.4,.25), (.8,.6,.5)])
def test_planar_margin_is_absolute_not_a_fixed_percentage(dimensions):
    geometry = freeze_geometry(dimensions, (0.,0.,-.04), (0.,0.,0.,1.),
                               load_attachment_geometry_policy())
    assert geometry.conservative.dimensions_wdh == pytest.approx(
        (dimensions[0]+.02, dimensions[1]+.02, dimensions[2]))
    assert geometry.conservative.limits.size_growth_fraction_wdh[2] == 0.


@pytest.mark.parametrize('value', [-.01, True, float('nan'), float('inf')])
def test_invalid_planar_padding_refused(value):
    from luggage_description.payload_geometry.payload_envelope import PlanarPaddingPolicy
    with pytest.raises(ValueError):
        PlanarPaddingPolicy(value)
