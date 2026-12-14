"""One phase-aware conversion from settled box centre to tool waypoints."""
from luggage_description.frame_transforms import rotate_vector
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.place.waypoint_generator import (
    DEFAULT_PLACE_CLEARANCE_Z, EXIT_EXTRA_LIFT_M, PLACE_RELEASE_GAP_M, corridor_clearance,
)


def placement_waypoints(world_from_container, settled_container, box_from_tcp, *,
                        measured_height, corridor_surface_max=None, vertical=None):
    settled = world_from_container.compose(settled_container)
    gap = PLACE_RELEASE_GAP_M if vertical is None else vertical.release_gap_m
    released_container = Transform(tuple(v+d for v,d in zip(settled_container.translation,
        (0.,0.,gap))), settled_container.quaternion_xyzw)
    released = world_from_container.compose(released_container)
    release_tool = released.compose(box_from_tcp)
    clearance = corridor_clearance(corridor_surface_max, measured_height,
        release_tool.translation[2], DEFAULT_PLACE_CLEARANCE_Z)
    up = rotate_vector(world_from_container.quaternion_xyzw, (0.,0.,1.))
    def raised(distance):
        return Transform(tuple(p+distance*n for p,n in zip(release_tool.translation, up)),
                         release_tool.quaternion_xyzw)
    if vertical is not None:
        return (settled, released, release_tool, raised(vertical.entry_above_release_m),
                raised(vertical.retreat_above_release_m))
    return settled, released, release_tool, raised(clearance), raised(clearance+EXIT_EXTRA_LIFT_M)
