"""Cheap measured-volume ranking before spending bounded native tool checks."""
import math
import numpy as np
from luggage_planning.placement_prior.clearance_geometry import projected_half_extents
from luggage_description.placement_rotation import PlacementRotation


def rank_payload_clearance(candidates, box_wdh, volume, margin, *, hull=None,
                           geometry=None, release_gap_m=0., vertical_margin=None,
                           approach_clearance_m=0., preserve_packing_order=False, on_hint=None,
                           scene_bounds=()):
    """Prioritize clear payload AABBs, retaining solver order within each group.

    Input volume has already passed snapshot admission. This does not authorize
    any grasp or reject a requested target; native tool checks still decide.
    Blocked candidates remain as fallback since an AABB can overestimate an
    oriented box. Include the existing vertical approach sweep when supplied;
    a clear release pose alone does not imply a clear descent. Prefix sums bound
    each candidate query to eight array reads. No obstacle or candidate is removed.
    """
    nx, ny, nz = map(int, volume.dimensions_xyz)
    states = (np.frombuffer(volume.states,dtype=np.uint8) if isinstance(volume.states,bytes)
              else np.asarray(volume.states)).reshape(nz, ny, nx)
    active = np.asarray(volume.active, dtype=bool).reshape(nz, ny, nx)
    prefix = np.pad((active & (states != 1)).astype(np.int32), ((1, 0),) * 3)
    for axis in range(3):
        prefix = prefix.cumsum(axis=axis)
    origin = np.asarray(volume.origin_container)
    resolution = float(volume.resolution_m)
    maximum = np.array([nx, ny, nz])
    ranked = []
    for index, candidate in enumerate(candidates):
        yaw = float(candidate['heading_theta'])
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        center = np.asarray(candidate['center_container'])
        rotation = PlacementRotation(yaw, candidate.get('depth_up', False))
        dimensions = rotation.base_size(box_wdh)
        projected_half = None
        if geometry is not None:
            quat = rotation.quaternion()
            center,envelope_quat=geometry.conservative_pose_at_box(center,quat)
            center=np.asarray(center)
            dimensions=geometry.conservative.dimensions_wdh
            # The frozen enclosure is tool-aligned, not nominal-box-aligned.
            # Use its full pose, including the measured contact tilt. The AABB
            # is a ranking overestimate; native oriented collision stays final.
            projected_half=projected_half_extents(dimensions,envelope_quat)
        center=center+np.array([0.,0.,release_gap_m+approach_clearance_m/2])
        width, depth, height = dimensions
        mz=margin if vertical_margin is None else vertical_margin
        if projected_half is None:
            projected_half=np.array([(c*width+s*depth)/2,(s*width+c*depth)/2,height/2])
        half = projected_half + np.array([margin,margin,mz+approach_clearance_m/2])
        outside_hull=False
        if hull is not None:
            from luggage_description.container_geometry import contains_oriented_box
            hull_dimensions,hull_yaw=(dimensions,yaw) if geometry is None else (2*projected_half,0.)
            outside_hull=any(not contains_oriented_box(hull,
                center+np.array([0.,0.,offset]),hull_dimensions,hull_yaw,margin=margin,floor_margin=0.)
                for offset in (-approach_clearance_m/2,approach_clearance_m/2))
        lower = np.maximum(0, np.minimum(maximum, np.floor((center-half-origin)/resolution).astype(int)))
        upper = np.maximum(0, np.minimum(maximum, np.ceil((center+half-origin)/resolution).astype(int)))
        x0, y0, z0 = lower; x1, y1, z1 = upper
        count = (prefix[z1,y1,x1]-prefix[z0,y1,x1]-prefix[z1,y0,x1]-prefix[z1,y1,x0]
                 +prefix[z0,y0,x1]+prefix[z0,y1,x0]+prefix[z1,y0,x0]-prefix[z0,y0,x0])
        # Existing scene boxes already carry their frozen representation. Do
        # not apply the O-only padding a second time to that representation.
        scene_half=projected_half+np.array([0.,0.,approach_clearance_m/2])
        scene_blocked=any(np.all(center+scene_half > np.asarray(low)) and
            np.all(center-scene_half < np.asarray(high)) for low,high in scene_bounds)
        blocked=bool(count) or scene_blocked
        if on_hint is not None:on_hint(candidate['candidate_id'],outside_hull,blocked)
        ranked.append((outside_hull, blocked, index, candidate))
    def key(row):
        if preserve_packing_order:
            candidate = row[3]
            return (float(candidate['support_layer_z']), -float(candidate['depth_m']),
                    float(candidate.get('detail', {}).get('layout_expansion_m2', 0.)), *row[:3])
        return row[:3]
    return [row[3] for row in sorted(ranked, key=key)]
