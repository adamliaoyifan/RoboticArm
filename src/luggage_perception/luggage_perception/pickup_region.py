"""Keep a single measured instance consistent across RGB boxes and both masks."""
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import yaml

from luggage_description.pickup_profile import PreviewSuction
from luggage_description.runtime_profile import StrictLoader
from .semantic_segmenter import LABEL_BACKGROUND, LABEL_CARGO, compact_detections


def preview_peak_to_valley_m(path):
    """Read the threshold alone for legacy diagnostics without a camera preview."""
    return PreviewSuction.load(path).max_peak_to_valley_m


@dataclass(frozen=True)
class PickupRegion:
    image_size: tuple
    bbox: tuple

    @classmethod
    def load(cls, path):
        try:
            data = yaml.load(Path(path).read_text(), Loader=StrictLoader)
        except yaml.YAMLError as error:
            raise ValueError("INVALID_PICKUP_REGION") from error
        if not isinstance(data, dict) or set(data) != {'image_size', 'bbox'}:
            raise ValueError('PICKUP_REGION_CONFIG_REQUIRED')
        width, height = data['image_size']
        x0, y0, x1, y1 = data['bbox']
        if (any(type(v) is not int for v in (width, height, x0, y0, x1, y1))
                or not 0 <= x0 < x1 <= width or not 0 <= y0 < y1 <= height):
            raise ValueError('INVALID_PICKUP_REGION')
        return cls((width, height), (x0, y0, x1, y1))

    def apply(self, frame):
        if frame.label_map.shape != self.image_size[::-1]:
            raise ValueError('PICKUP_REGION_IMAGE_SIZE_MISMATCH')
        left, top, right, bottom = self.bbox
        candidates = []
        for box in frame.detections:
            if box['label'] != LABEL_CARGO or not box.get('accepted') or box.get('held'):
                continue
            x0, y0, x1, y1 = box['bbox']
            if left <= x0 < x1 <= right and top <= y0 < y1 <= bottom:
                candidates.append(box)
        labels = frame.label_map.copy()
        ids = np.zeros(labels.shape, dtype=np.uint16)
        selected = ()
        if len(candidates) == 1 and frame.instance_map is not None:
            box = candidates[0]
            instance = box.get('instance_id', 0)
            if instance > 0:
                x0, y0, x1, y1 = box['bbox']
                region = np.s_[y0:y1, x0:x1]
                mask = (frame.instance_map[region] == instance) & (labels[region] == LABEL_CARGO)
                if mask.any():
                    ids[region][mask] = instance
                    selected = (box,)
        labels[(labels == LABEL_CARGO) & (ids == 0)] = LABEL_BACKGROUND
        stats = dict(frame.stats, pickup_region=list(self.bbox), pickup_candidates=len(candidates),
                     detections=compact_detections(selected), detection_count=len(selected),
                     label_counts={int(i):int((labels == i).sum()) for i in np.unique(labels)})
        return replace(frame, detections=selected, label_map=labels, instance_map=ids, stats=stats)
