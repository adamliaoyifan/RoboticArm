"""Exact entry-survey coverage of one immutable, complete native snapshot.

Known occupied cells count as surveyed; coverage does not mean empty or grant
motion permission. Legacy empty declarations remain unconfirmed. No sampling
or surface-column proxy can satisfy this full-volume gate.
"""
from dataclasses import asdict, dataclass
import math

from luggage_mapping.regions import NativeGrid
from luggage_mapping.snapshot import MapSnapshot, require_surface_volume_binding
from luggage_mapping.source import OperationMapSource


SOURCE_NAMES = ('unknown', 'sensor', 'legacy_declared', 'structure', 'verified_free')
LEGAL_STATE_SOURCES = {0: (0,), 1: (1, 2, 4), 2: (1, 3)}


@dataclass(frozen=True)
class EntryCoverage:
    """Coverage and original source identity, with immutable exact cell keys.

    ``unknown_keys`` contains every unconfirmed active cell, including legacy
    declarations, in ascending native linear order: x + nx * (y + ny * z).
    Source counts cover active cells only and retain all five source classes.
    """

    complete: bool
    active_count: int
    unconfirmed_count: int
    source_counts: tuple
    unknown_keys: tuple
    source: OperationMapSource

    def record(self):
        return {
            'complete': self.complete,
            'active_count': self.active_count,
            'unconfirmed_count': self.unconfirmed_count,
            'source_counts': dict(self.source_counts),
            'unknown_keys': list(self.unknown_keys),
            'source': asdict(self.source),
        }


def evaluate_entry_coverage(snapshot: MapSnapshot) -> EntryCoverage:
    """Count every active voxel; malformed or unbound evidence raises ValueError.

    Sensor free/occupied and structural occupied cells are confirmed. Verified
    free cells additionally require the snapshot's verified-empty authority
    digest. Unknown and legacy-declared free cells make coverage incomplete.
    Grid origin is container-absolute; dimensions are voxel counts only.
    """
    if type(snapshot) is not MapSnapshot or type(snapshot.source) is not OperationMapSource:
        raise ValueError('ENTRY_COVERAGE_TYPED_SNAPSHOT_REQUIRED')
    volume, source = snapshot.volume, snapshot.source
    if source != volume.source:
        raise ValueError('ENTRY_COVERAGE_SNAPSHOT_SOURCE_MISMATCH')
    require_surface_volume_binding(snapshot.surface, volume)
    grid = NativeGrid(volume.resolution_m, volume.origin_container, volume.dimensions_xyz)
    count = math.prod(grid.dimensions_xyz)
    if (type(volume.states) is not bytes or len(volume.states) != count
            or type(volume.active) is not tuple or len(volume.active) != count
            or type(volume.evidence_sources) is not bytes
            or len(volume.evidence_sources) != count):
        raise ValueError('ENTRY_COVERAGE_COMPLETE_VOLUME_REQUIRED')

    counts = [0] * len(SOURCE_NAMES)
    unknown_keys = []
    active_count = 0
    for key, (state, active, evidence) in enumerate(zip(
            volume.states, volume.active, volume.evidence_sources)):
        if (type(active) is not bool or state not in LEGAL_STATE_SOURCES
                or evidence not in LEGAL_STATE_SOURCES[state]
                or (not active and (state != 0 or evidence != 0))):
            raise ValueError('ENTRY_COVERAGE_INVALID_CELL_PROVENANCE')
        if not active:
            continue
        if evidence == 4 and not source.verified_empty_sha256:
            raise ValueError('ENTRY_COVERAGE_VERIFIED_EMPTY_IDENTITY_REQUIRED')
        active_count += 1
        counts[evidence] += 1
        if evidence in (0, 2):
            unknown_keys.append(key)
    if active_count == 0:
        raise ValueError('ENTRY_COVERAGE_NO_ACTIVE_CELLS')
    return EntryCoverage(
        complete=not unknown_keys,
        active_count=active_count,
        unconfirmed_count=len(unknown_keys),
        source_counts=tuple(zip(SOURCE_NAMES, counts)),
        unknown_keys=tuple(unknown_keys),
        source=source,
    )
