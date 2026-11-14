"""Offline seed quality hints; never a carrying or trajectory certificate."""
import math


def joint_limit_margin(joints, limits):
    """Signed minimum margin against the actual IK model's bounded joints."""
    joints, limits = tuple(joints), tuple(limits)
    if not joints or len(joints) != len(limits):
        raise ValueError('joint/limit count mismatch')
    margins = []
    for value, (lower, upper) in zip(joints, limits):
        if not all(math.isfinite(v) for v in (value, lower, upper)) or lower >= upper:
            raise ValueError('finite bounded joints required')
        margins.append(min(value-lower, upper-value))
    return min(margins)


def local_joint_travel(start, goal):
    """L2 travel in stored joint winding, without wrapping through joint stops."""
    start, goal = tuple(start), tuple(goal)
    if not start or len(start) != len(goal):
        raise ValueError('joint count mismatch')
    if not all(math.isfinite(v) for v in start+goal):
        raise ValueError('finite joints required')
    return math.sqrt(sum((a-b)**2 for a, b in zip(start, goal)))
