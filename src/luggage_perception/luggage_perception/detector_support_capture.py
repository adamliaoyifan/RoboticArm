"""Optional support replay capture; owns success/failure quotas separately."""
import os
from pathlib import Path

from luggage_perception.support_geometry_capture import SupportGeometryCapture


class DetectorSupportCapture:
    def __init__(self):
        self._success = None
        self._failure = None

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
