"""Complete native-grid evidence shared by O and G readers.

A snapshot is read-only evidence, never motion permission. Partial cell blocks
remain in regions.py and cannot masquerade as a complete volume here.
"""
from dataclasses import dataclass
from typing import Protocol

from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface


@dataclass(frozen=True)
class MapVolume:
    source: OperationMapSource
    resolution_m: float
    origin_container: tuple
    dimensions_xyz: tuple
    states: bytes
    active: tuple


@dataclass(frozen=True)
class MapSnapshot:
    source: OperationMapSource
    surface: ConfirmedSurface
    volume: MapVolume


class SnapshotPort(Protocol):
    """One deadline per capture; adapters own all token/lease cleanup."""
    def capture(self, *, scene_revision, request_id, expected_epoch,
                expected_revision, deadline, require_latest=True) -> MapSnapshot: ...

    def current(self, source: OperationMapSource, *, deadline) -> bool: ...

    def planning_current(self, checked: MapSnapshot, *, deadline) -> bool: ...


def same_planning_content(left, right):
    """Exact consumer content, excluding provenance and fusion bookkeeping.

    Callers separately check backend, epoch, configuration, generation and
    monotonic revisions/acquisition. This comparison never refreshes old time.
    """
    a, b = left.volume, right.volume
    if (a.resolution_m, a.origin_container, a.dimensions_xyz, a.states, a.active) != (
            b.resolution_m, b.origin_container, b.dimensions_xyz, b.states, b.active):
        return False
    a, b = left.surface.record(), right.surface.record()
    return all(a[key] == b[key] for key in (
        'floor_z_container', 'ceiling_z_container', 'resolution_m',
        'origin_xy_container', 'state', 'surface_z_container'))
