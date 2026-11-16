"""Adapt the frozen attachment once; packing never imports planning."""
from luggage_packing.placement_geometry import PlacementGeometry, rotation
from luggage_description.payload_geometry.attachment_geometry import AttachmentGeometry


def placement_geometry(geometry):
    if type(geometry) is not AttachmentGeometry:
        raise ValueError('ATTACHMENT_GEOMETRY_REQUIRED')
    # Use the canonical owner transform, including off-center contact and tilt.
    position, quaternion = geometry.conservative_pose_at_box((0.,0.,0.),(0.,0.,0.,1.))
    return PlacementGeometry(geometry.measured_dimensions_wdh,
        geometry.conservative.dimensions_wdh, position, tuple(map(tuple,rotation(quaternion))),
        geometry.digest())
