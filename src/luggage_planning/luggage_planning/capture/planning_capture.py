#!/usr/bin/env python3
"""Plain candidate records kept when a route attempt stops early."""

from __future__ import division


def normalize_targets(value):
    """Pose pairs, a JSON string, or that string split into characters."""
    if isinstance(value, str):
        import json
        try:
            value = json.loads(value)
        except ValueError:
            return []
    if (isinstance(value, list) and value
            and all(isinstance(item, str) and len(item) == 1 for item in value)):
        import json
        try:
            value = json.loads("".join(value))
        except ValueError:
            return []
    pairs = []
    for item in value or []:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            continue
        position, quaternion = item
        if (not isinstance(position, (list, tuple)) or len(position) != 3
                or not isinstance(quaternion, (list, tuple))
                or len(quaternion) != 4):
            continue
        try:
            pairs.append([
                [float(v) for v in position],
                [float(v) for v in quaternion],
            ])
        except (TypeError, ValueError):
            continue
    return pairs


def candidate_complete(cand):
    if not isinstance(cand, dict):
        return False
    if not cand.get("candidate_id"):
        return False
    pose = cand.get("slot_pose") or {}
    position = pose.get("position")
    quaternion = pose.get("quaternion_xyzw")
    if (not isinstance(position, list) or len(position) != 3
            or not isinstance(quaternion, list) or len(quaternion) != 4):
        return False
    if not normalize_targets(cand.get("targets")):
        return False
    if not isinstance(cand.get("seed_sources"), list):
        return False
    if not cand.get("reachability"):
        return False
    return True
