"""Eval-only declared-size fixture: perception emits the spawner's declared size.

Chain modules must not consume privileged (GT/spawn) information
(docs/architecture/privilege_boundary.md, exception 5 "eval fixtures"). This
module exists for that exception only and is enabled by the explicit
``eval_declared_size`` launch argument (default off): the detector replaces
the measured width/depth/height of a detection with the spawner's declared
size and labels every receipt ``eval_perfect_geometry``. The suction top
domain is built from that same detection, so the domain/detection binding in
``ros_suction_domain.require_matching_detection`` holds unchanged. A run that
uses it is a planning-and-execution result, never a perception result.
"""
import copy
import json
import math
import threading
import time

INPUT_SOURCE = 'eval_perfect_geometry'
TOPIC = '/luggage/perception/size_eval/spawned'
# The ground truth must describe the box that was measured: the top-face
# estimator reads 0.88-1.01 of the catalog size (2026-12-04, three catalog
# sizes), so a declared size outside 0.85-1.35 of it is refused.
PLAUSIBLE_RATIO = (0.85, 1.35)
# The spawner announces the box identity (/luggage/current_box) and its
# ground truth back to back; the truth may lead the identity by this much.
IDENTITY_LEAD_S = 2.0
SIZE_TOLERANCE_M = 1e-9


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


def declared_size(detection, payload):
    """Return ``(detection carrying the declared W/D/H, receipt)``.

    Pose, yaw and the height-source stamp are copied: the pick gate
    authorizes on measured height, so the stamp is left as measured and the
    receipt carries the label. The measured top face is kept, so the centre
    moves by half the height difference.
    """
    receipt = declared_receipt(payload, (detection.width, detection.depth, detection.height))
    declared = copy.deepcopy(detection)
    declared.width, declared.depth, declared.height = receipt['declared_dimensions_wdh']
    declared.pose.position.z += (detection.height-declared.height)*0.5
    declared.aspect_ratio = max(declared.width, declared.depth)/min(declared.width, declared.depth)
    return declared, receipt


def witnessed_receipt(detection, payload):
    """Receipt that an observed detection already carries the declared size."""
    seen = [float(detection.width), float(detection.depth), float(detection.height)]
    receipt = declared_receipt(payload, seen)
    if any(abs(a-b) > SIZE_TOLERANCE_M for a, b in zip(receipt['declared_dimensions_wdh'], seen)):
        raise ValueError('DECLARED_SIZE_NOT_APPLIED')
    return dict(receipt, detection_dimensions_wdh=seen)


class DeclaredSizeGroundTruth:
    """Latest ground truth, bound to the box identity the spawner announced."""

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self.payload = None
        self.received_at = None
        self.count = 0
        self.identity_changed_at = None

    def on_identity_change(self):
        with self._lock:
            self.identity_changed_at = self._clock()

    def on_ground_truth(self, message):
        payload = json.loads(message.data)
        with self._lock:
            self.payload, self.received_at = payload, self._clock()
            self.count += 1

    def current(self):
        """``(payload, '')`` for the announced box, else ``(None, reason)``."""
        with self._lock:
            if self.payload is None:
                return None, 'DECLARED_SIZE_GROUND_TRUTH_MISSING'
            if self.identity_changed_at is None:
                return None, 'DECLARED_SIZE_IDENTITY_UNKNOWN'
            if self.received_at < self.identity_changed_at-IDENTITY_LEAD_S:
                return None, 'DECLARED_SIZE_GROUND_TRUTH_STALE'
            return self.payload, ''
