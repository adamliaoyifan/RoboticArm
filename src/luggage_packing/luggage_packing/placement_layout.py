"""Measured-layout compactness hint; never a feasibility or future-capacity claim."""
import numpy as np


def annotate_layout_expansion(candidates, surface):
    """Rank equal-layer/depth proposals by added occupied XY bounding area.

    Only observed occupied columns above the inner floor contribute. Unknown
    columns and planned slots are not inferred cargo. This cheap global envelope
    is a tie breaker, not a free-space decomposition or a capacity certificate.
    """
    occupied = ((np.asarray(surface['state']) == 'occupied')
                & (np.asarray(surface['height']) > 0.))
    indices = np.argwhere(occupied)
    if len(indices) == 0:
        return
    resolution = float(surface['resolution'])
    origin = np.asarray(surface.get('origin_local',
        [-float(v)/2 for v in surface['inner_size'][:2]]))
    lower = origin + indices.min(axis=0)*resolution
    upper = origin + (indices.max(axis=0)+1)*resolution
    existing_area = float(np.prod(upper-lower))
    for candidate in candidates:
        center = np.asarray(candidate['center_container'][:2])
        half = np.asarray(candidate['footprint'])/2
        area = float(np.prod(np.maximum(upper, center+half)-np.minimum(lower, center-half)))
        candidate.setdefault('detail', {})['layout_expansion_m2'] = max(0., area-existing_area)
