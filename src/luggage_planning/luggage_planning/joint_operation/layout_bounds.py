"""Conservative bounds for minimizing a lexicographic layout vector.

A strictly worse exact prefix cannot win through any suffix or motion duration.
Equal prefixes, missing evidence and nonfinite values never authorize pruning.
This is preference dominance, not collision rejection or proof of infeasibility.
"""
import math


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
