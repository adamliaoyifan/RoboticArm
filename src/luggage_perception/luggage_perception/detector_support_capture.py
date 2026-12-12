"""Optional support replay capture; owns success/failure quotas separately."""
import json
import os
from pathlib import Path

from luggage_perception.support_geometry_capture import SupportGeometryCapture


class DetectorSupportCapture:
    MAX_HISTORY_ROWS = 1024

    def __init__(self):
        self._success = None
        self._failure = None
        self._history_rows = 0

    def record_window(self, identity, message, yaw, estimate, pipeline, warn):
        """Record measurements before the stationary window replaces the box bounds."""
        root = os.environ.get('ELFIN_SUPPORT_CAPTURE')
        if not root:
            return
        if self._history_rows >= self.MAX_HISTORY_ROWS:
            warn('support geometry history limit reached')
            return
        try:
            position = message.pose.position
            row = dict(identity=identity, frame_id=message.header.frame_id,
                       stamp_ns=estimate.stamps_ns[-1], stamps_ns=estimate.stamps_ns,
                       support_history=pipeline.support_history_snapshot(),
                       center_xyz=(position.x, position.y, position.z), yaw=float(yaw),
                       dimensions=(message.width, message.depth, message.height))
            path = Path(root)/'body_history.jsonl'
            with path.open('a' if self._history_rows else 'x') as stream:
                stream.write(json.dumps(row, allow_nan=False) + '\n')
            self._history_rows += 1
        except (OSError, TypeError, ValueError) as error:
            warn('support geometry history capture failed: %s' % error)

    def record(self, *, identity, stamp_ns, cargo, raw, pipeline, result, source, warn):
        root = os.environ.get('ELFIN_SUPPORT_CAPTURE', '')
        if not root:
            return
        if result.height_valid:
            try:
                if self._success is None:
                    self._success = SupportGeometryCapture(root)
                self._success.capture(identity, stamp_ns, cargo, raw, pipeline.config,
                                      result, pipeline.support_history_snapshot())
            except Exception as error:
                warn('support geometry capture failed: %s' % error)
        elif source == 'measure' and result.top_valid and raw is not None:
            try:
                if self._failure is None:
                    self._failure = SupportGeometryCapture(
                        Path(root) / 'failures', max_cases=8, max_case_bytes=16*1024*1024)
                self._failure.capture((*identity, stamp_ns), stamp_ns, cargo, raw,
                                      pipeline.config, result, pipeline.support_history_snapshot(),
                                      allow_invalid=True)
            except Exception as error:
                warn('failed support geometry capture failed: %s' % error)
