"""Eval-only declared-size fixture: plan with the spawner's declared box size.

The online chain must never read the spawned size
(docs/architecture/privilege_boundary.md). This module exists for that
boundary's "evaluation fixtures" exception only: it replaces the measured
width/depth/height of an observed detection with the spawner's ground truth
from ``/luggage/perception/size_eval/spawned`` and labels every receipt
``eval_perfect_geometry``. A run that uses it is a planning-and-execution
result, never a perception result.
"""
import copy
import math

INPUT_SOURCE = 'eval_perfect_geometry'
TOPIC = '/luggage/perception/size_eval/spawned'
# The ground truth must describe the box that was measured: the top-face
# estimator reads 0.88-1.01 of the catalog size (2026-12-04, three catalog
# sizes), so a declared size outside 0.85-1.35 of it fails closed.
PLAUSIBLE_RATIO = (0.85, 1.35)


def declared_receipt(payload, measured):
    """Validate ground truth against the measured size; return the receipt."""
    size = [float(value) for value in payload['command_size']]
    measured = [float(value) for value in measured]
    if len(size) != 3 or any(not math.isfinite(value) or value <= 0. for value in size):
        raise ValueError('DECLARED_SIZE_INVALID')
    low, high = PLAUSIBLE_RATIO
    for declared, seen in zip(size, measured):
        if not low*seen <= declared <= high*seen:
            raise ValueError('DECLARED_SIZE_MEASUREMENT_MISMATCH')
    return dict(size_source=INPUT_SOURCE, catalog_id=str(payload.get('catalog_id', '')),
                declared_dimensions_wdh=size, measured_dimensions_wdh=measured)


def apply_declared_size(detection, payload):
    """Return ``(copy of detection with the declared W/D/H, receipt)``.

    Pose, yaw, candidates and the height-source stamp are copied unchanged:
    the pick gate authorizes on measured height, so the stamp is left as
    measured and the receipt carries the label instead.
    """
    receipt = declared_receipt(payload, (detection.width, detection.depth, detection.height))
    declared = copy.deepcopy(detection)
    declared.width, declared.depth, declared.height = receipt['declared_dimensions_wdh']
    return declared, receipt
