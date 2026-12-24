"""Check post-filter cargo detections against the requested box and image time."""

from luggage_perception.semantic_segmenter import LABEL_CARGO


def yolo_boxes_ready(seg_stats, expected_generation, expected_id=None,
                     min_stamp=None):
    """True when post-mask-filter YOLO published a cargo box for this spawn.

    *raw_cargo* is after self-body / row-band drop and before temporal hold,
    so a held box from the previous suitcase cannot unblock the wait.
    *min_stamp* rejects stats whose image stamp is older than spawn.
    """
    if not isinstance(seg_stats, dict):
        return False
    try:
        gen = int(seg_stats.get("generation") or 0)
        expected = int(expected_generation)
    except (TypeError, ValueError):
        return False
    if gen != expected:
        return False
    if expected_id is not None:
        got_id = str(seg_stats.get("instance_id") or "")
        if got_id != str(expected_id):
            return False
    if min_stamp is not None:
        try:
            stamp = float(seg_stats.get("stamp"))
        except (TypeError, ValueError):
            return False
        if stamp + 1e-9 < float(min_stamp):
            return False
    if bool(seg_stats.get("raw_cargo")):
        return True
    n_cargo = 0
    for det in seg_stats.get("detections") or []:
        if not isinstance(det, dict) or det.get("held"):
            continue
        try:
            label = int(det.get("label", -1))
        except (TypeError, ValueError):
            continue
        if label == LABEL_CARGO:
            n_cargo += 1
    return n_cargo > 0


def first_yolo_ready(records, expected_generation, expected_id=None,
                     min_stamp=None):
    """Return the first stats dict in *records* that satisfies the YOLO gate.

    Callers pass newest-first so a matching sample in the ring wins over a
    stale latest latch appended at the end.
    """
    for stats in records or ():
        if yolo_boxes_ready(
                stats, expected_generation, expected_id=expected_id,
                min_stamp=min_stamp):
            return stats
    return None
