"""One phase-aware conversion from settled box centre to tool waypoints."""
from luggage_description.frame_transforms import rotate_vector
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.place.waypoint_generator import (
    DEFAULT_PLACE_CLEARANCE_Z, EXIT_EXTRA_LIFT_M, PLACE_RELEASE_GAP_M, corridor_clearance,
)


def placement_waypoints(world_from_container, settled_container, box_from_tcp, *,
                        measured_height, corridor_surface_max=None, vertical=None, depth_up=False):
    settled = world_from_container.compose(settled_container)
    gap = PLACE_RELEASE_GAP_M if vertical is None else vertical.release_gap_m
    released_container = Transform(tuple(v+d for v,d in zip(settled_container.translation,
        (0.,0.,gap))), settled_container.quaternion_xyzw)
    released = world_from_container.compose(released_container)
    release_tool = released.compose(box_from_tcp)
    up = rotate_vector(world_from_container.quaternion_xyzw, (0.,0.,1.))
    # The suction point is now on a side. Its Z no longer describes the top.
    top_z = (released.translation[2] + measured_height/2 if depth_up
             else release_tool.translation[2])
    clearance = corridor_clearance(corridor_surface_max, measured_height,
                                   top_z, DEFAULT_PLACE_CLEARANCE_Z)

    def offset(direction, distance):
        return Transform(tuple(p+distance*n for p,n in zip(release_tool.translation, direction)),
                         release_tool.quaternion_xyzw)

    if depth_up:
        if vertical is not None:
            raise ValueError('DEPTH_UP_REQUIRES_NATIVE_PLACEMENT')
        # Descend with the attached payload. After release, withdraw along the
        # original pickup face normal instead of dragging the cup up the side.
        outward = rotate_vector(release_tool.quaternion_xyzw, (0., 0., -1.))
        return (settled, released, release_tool, offset(up, clearance),
                offset(outward, DEFAULT_PLACE_CLEARANCE_Z))

    if vertical is not None:
        return (settled, released, release_tool, offset(up, vertical.entry_above_release_m),
                offset(up, vertical.retreat_above_release_m))
    return settled, released, release_tool, offset(up, clearance), offset(up, clearance+EXIT_EXTRA_LIFT_M)
