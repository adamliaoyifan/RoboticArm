"""Explicit empty declarations, separate from sensor probability and time.

The Store owns the lifetime receipt. This module defines immutable command and
receipt values and checks their premises without reading or mutating a mapper.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class EmptyDeclaration:
    producer: str
    expected_epoch: str
    config_digest: str
    declared_by: str

    def rejection(self, *, epoch, config_digest, geometry_hash,
                  expected_geometry_hash, pristine, stamp_ns):
        if (not self.declared_by.strip() or not self.expected_epoch
                or not self.config_digest or not expected_geometry_hash):
            return 'INVALID_EMPTY_DECLARATION'
        if self.producer != 'grid_g':
            return 'INITIALIZATION_PRODUCER_MISMATCH'
        if self.expected_epoch != epoch:
            return 'EPOCH_MISMATCH'
        if self.config_digest != config_digest:
            return 'INITIALIZATION_CONFIG_MISMATCH'
        if expected_geometry_hash != geometry_hash:
            return 'GEOMETRY_HASH_MISMATCH'
        if not pristine:
            return 'INITIALIZATION_MAP_NOT_EMPTY'
        if not 0 < stamp_ns < 2**63:
            return 'INITIALIZATION_CLOCK_INVALID'
        return None


@dataclass(frozen=True)
class EmptyInitialization:
    initialization_id: str
    declared_by: str
    stamp_ns: int
    epoch: str
    fingerprint: str

    def replay_rejection(self, operation_id, fingerprint, epoch):
        if operation_id != self.initialization_id:
            return 'INITIALIZATION_ALREADY_USED'
        if fingerprint != self.fingerprint:
            return 'OPERATION_ID_CONFLICT'
        if epoch != self.epoch:
            return 'INITIALIZATION_REVOKED'
        return None
