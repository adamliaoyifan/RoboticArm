"""Offline, height-specific evidence from native prescan voxels."""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray


UNKNOWN, FREE, OCCUPIED, INACTIVE = 0, 1, 2, 3
Mask = NDArray[np.bool_]


@dataclass(frozen=True)
class Projection:
    """Each mask is indexed by [y, x] in the original grid."""

    unknown: Mask
    noncontact: Mask
    hypothetical_noncontact: Mask
    unresolved: Mask
    body_unknown: Mask
    body_blocked: Mask
    contact_unknown: Mask
    contact: Mask
    clear_from: NDArray[np.int32]


def project(states: NDArray[np.uint8], bottom: int, stop: int, *,
            observed: NDArray[np.uint8] | None = None) -> Projection:
    """Check body layers [bottom, stop) and the contact layer bottom - 1.

    Unknown and highest occupied surface are whole-column properties. A
    noncontact result only certifies the checked layers of an unknown column.
    """
    if (not isinstance(states, np.ndarray) or np.ma.isMaskedArray(states)
            or states.dtype != np.uint8 or states.ndim != 3 or 0 in states.shape):
        raise ValueError("expected a nonempty native uint8 grid [z, y, x]")
    for edge in (bottom, stop):
        if isinstance(edge, bool) or not isinstance(edge, (int, np.integer)):
            raise ValueError("grid edges must be integers")
    bottom, stop = int(bottom), int(stop)
    if not 1 <= bottom < stop <= states.shape[0]:
        raise ValueError("contact layer and nonempty body must fit in the grid")
    if states.max() > INACTIVE:
        raise ValueError("invalid native voxel state")

    body = states[bottom:stop]
    below = states[bottom - 1]
    occupied = states == OCCUPIED
    unknown = (states == UNKNOWN).any(axis=0) & ~occupied.any(axis=0)
    clear = unknown & (below == FREE) & (body == FREE).all(axis=0)
    evidence = states if observed is None else observed
    if observed is not None:
        if (not isinstance(observed, np.ndarray) or np.ma.isMaskedArray(observed)
                or observed.shape != states.shape or observed.dtype != states.dtype
                or observed.max() > INACTIVE):
            raise ValueError("expected matching native observations")
    # First layer of the contiguous observed-free run ending at stop.
    # stop means no such run. Nothing is inferred below this edge.
    clear_from = np.full(states.shape[1:], stop, dtype=np.int32)
    for level in range(stop - 1, -1, -1):
        extend = (clear_from == level + 1) & (evidence[level] == FREE)
        clear_from[extend] = level
    noncontact = clear & (clear_from < bottom)
    return Projection(
        clear_from=clear_from,
        unknown=unknown,
        noncontact=noncontact,
        hypothetical_noncontact=clear & ~noncontact,
        unresolved=unknown & ~noncontact,
        body_unknown=(body == UNKNOWN).any(axis=0),
        body_blocked=((body == OCCUPIED) | (body == INACTIVE)).any(axis=0),
        contact_unknown=below == UNKNOWN,
        contact=(below == OCCUPIED) & ~occupied[bottom:].any(axis=0),
    )
