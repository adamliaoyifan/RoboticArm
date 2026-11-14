"""Cheap immutable map reference for issuing a complete-map preparation request.

It is neither a volume nor execution authorization. The preparation owner must
independently capture and validate its complete snapshot at this reference.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class MapReference:
    producer: str
    epoch: str
    map_revision: int
    geometry_hash: str
