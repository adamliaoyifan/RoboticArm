"""Bounded comparison of already certified plans, never an admission gate."""
from .tracked_memory import TrackedList



class CertifiedLayoutSelection:
    """Anchor depth to the deepest certified region on the preferred layer.

    Scores start with (upper_layer, support_height, depth_region), followed by
    geometric quality. Keep the bounded certified set: an area preference band
    can change when a better rectangle arrives, so a previously losing point
    cannot be discarded. Selecting a shallower winner never moves the anchor.
    Callers own safety, freshness and the existing certified-branch budget.
    """

    def __init__(self, *, area_tolerance_cells=0):
        self.entries = TrackedList()
        self.area_tolerance_cells = area_tolerance_cells
        self.last_decision = None

    def retain(self, score, value):
        region = tuple(score[:3])
        quality = (*score[3:-2], region[2], *score[-2:])
        self.entries.append((quality, score, value, len(self.entries)))
        layer = min(entry[1][:2] for entry in self.entries)
        deepest = min(entry[1][2] for entry in self.entries if entry[1][:2] == layer)
        eligible = [entry for entry in self.entries
                    if entry[1][:2] == layer and entry[1][2] <= deepest + 1]
        excluded = {}
        eligible_ids = {entry[3] for entry in eligible}
        for entry in self.entries:
            if entry[3] not in eligible_ids:
                excluded[entry[3]] = 'support_layer_or_depth_window'
        bands = {}
        if self.area_tolerance_cells:
            # Production score: layer/depth, hull boundary count, -rectangle,
            # -opening area, fragments, gap, -alignment, wall gap, expansion,
            # motion duration, candidate ID. These are preferences, not gates.
            boundary = min(entry[1][3] for entry in eligible)
            excluded.update((entry[3], 'hull_boundary_count')
                            for entry in eligible if entry[1][3] != boundary)
            eligible = [entry for entry in eligible if entry[1][3] == boundary]
            # A closed opening must never become equivalent to a small but
            # connected opening merely because its area fits the band.
            if any(entry[1][5] < 0 for entry in eligible):
                excluded.update((entry[3], 'opening_disconnected')
                                for entry in eligible if entry[1][5] >= 0)
                eligible = [entry for entry in eligible if entry[1][5] < 0]
            for name, index in (('remaining_rectangle', 4), ('opening_area', 5)):
                best = min(entry[1][index] for entry in eligible)
                ceiling = best + self.area_tolerance_cells
                bands[name] = dict(best_negative_cells=best, maximum_negative_cells=ceiling)
                excluded.update((entry[3], name) for entry in eligible if entry[1][index] > ceiling)
                eligible = [entry for entry in eligible if entry[1][index] <= ceiling]
            selected = min(eligible, key=lambda entry: (*entry[1][6:-2], entry[1][2], *entry[1][-2:]))
        else:
            selected = min(eligible, key=lambda entry: entry[0])
        winner = selected[1][-1]
        deciding_fields = ('fragments', 'neighbor_gap', 'negative_alignment', 'wall_gap',
                           'layout_expansion', 'depth_region', 'motion_duration', 'candidate_id')
        for entry in eligible:
            if entry[3] == selected[3]:
                continue
            if self.area_tolerance_cells:
                left = (*entry[1][6:-2], entry[1][2], *entry[1][-2:])
                right = (*selected[1][6:-2], selected[1][2], *selected[1][-2:])
                excluded[entry[3]] = next((name for name, a, b in zip(deciding_fields, left, right)
                                          if a != b), 'stable_equal_score')
            else:
                excluded[entry[3]] = 'lexicographic_quality'
        self.last_decision = dict(winner=winner, winner_certificate_index=selected[3],
            support_layer=layer, deepest_region=deepest,
            area_tolerance_cells=self.area_tolerance_cells, bands=bands,
            eligible=[entry[3] for entry in eligible], excluded=excluded,
            certificates=[dict(index=entry[3], candidate_id=entry[1][-1]) for entry in self.entries])
        return selected[1], selected[2]
