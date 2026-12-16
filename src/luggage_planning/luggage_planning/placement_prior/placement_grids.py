"""Run the shared measured solver once per requested bearing face."""
from luggage_description.placement_rotation import PlacementRotation
from luggage_packing.placement_query import DIRECTED_PLACEMENT_YAWS, placement_query
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume


def grid_candidates(surface, dimensions, volume, grids, *, full_pool):
    if grids is None:
        grids = ((False, DIRECTED_PLACEMENT_YAWS),)
    verifier = KnownFreeVolume(evidence_from_volume(volume))
    cells = len(surface['state'])*len(surface['state'][0])
    candidates = []
    capacity = 0
    for depth_up, headings in grids:
        capacity += cells*len(headings)
        params = {'top_n': cells*len(headings), 'keep_rejected': 0} if full_pool else None
        size = PlacementRotation(0., depth_up).base_size(dimensions)
        result = placement_query(surface, size, allowed_yaws=headings,
                                 params=params, volume_verifier=verifier)
        for row in result['candidates']:
            if not row['feasible']:
                continue
            if depth_up:
                # Grid cell and yaw alone cannot distinguish the two faces.
                row['candidate_id'] = 'depth-up-' + row['candidate_id']
                row['depth_up'] = True
            candidates.append(row)
    return candidates, capacity


def grid_rotation(row):
    return PlacementRotation(float(row['heading_theta']), row.get('depth_up', False))
