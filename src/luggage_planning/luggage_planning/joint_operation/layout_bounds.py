"""Conservative bounds for minimizing a lexicographic layout vector.

A strictly worse exact prefix cannot win through any suffix or motion duration.
Equal prefixes, missing evidence and nonfinite values never authorize pruning.
This is preference dominance, not collision rejection or proof of infeasibility.
"""
import math
import hashlib
from dataclasses import dataclass


@dataclass(frozen=True)
class FiniteLayoutBound:
    """Exact minimum over an immutable, fully enumerated proposal group.

    This object owns only the proof, not the proposals or an incumbent decision.
    Its caller owns the frozen inputs and must consult the live incumbent each
    time. Missing/nonfinite member bounds disable the entire group shortcut.
    """
    group_id: str
    prefix: tuple
    count: int

    @classmethod
    def from_placements(cls, placements, prefix, *, namespace):
        members = tuple((p.slot_id, tuple(prefix(p))) for p in placements)
        if not members:
            return None
        width = len(members[0][1])
        if not width or any(len(value) != width for _, value in members):
            return None
        try:
            if not all(math.isfinite(v) for _, value in members for v in value):
                return None
        except TypeError:
            return None
        identity = hashlib.sha256(repr(members).encode()).hexdigest()
        return cls(namespace+'-'+identity, min(value for _, value in members), len(members))


def strictly_dominated_prefix(prefix, incumbent):
    if incumbent is None or not prefix or len(prefix) > len(incumbent):
        return False
    comparison = tuple(incumbent[:len(prefix)])
    try:
        if not all(math.isfinite(value) for value in (*prefix, *comparison)):
            return False
    except TypeError:
        return False
    return tuple(prefix) > comparison


def dominated_or_tied_layout(score, incumbent):
    """Compare all eight layout fields, excluding duration and candidate ID.

    The caller must supply a live certified incumbent and opt into sacrificing
    motion-duration tie breaks. This is never valid for a partial layout bound.
    """
    if incumbent is None or len(score) != 8 or len(incumbent) != len(score) + 2:
        return False
    comparison = tuple(incumbent[:-2])
    try:
        if not all(math.isfinite(value) for value in (*score, *comparison)):
            return False
    except (TypeError, ValueError, OverflowError):
        return False
    return tuple(score) >= comparison
