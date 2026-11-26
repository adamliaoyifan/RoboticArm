"""Bounded comparison of already certified plans, never an admission gate."""


class CertifiedLayoutSelection:
    """Anchor depth to the deepest certified region on the preferred layer.

    Scores start with (upper_layer, support_height, depth_region), followed by
    geometric quality. Keep one winner per region so a newly certified deeper
    region can move the window without losing its adjacent winner. Selecting a
    shallower winner never moves the anchor. Callers own safety and freshness.
    """

    def __init__(self):
        self.regions = {}

    def retain(self, score, value):
        region = tuple(score[:3])
        quality = (*score[3:-2], region[2], *score[-2:])
        previous = self.regions.get(region)
        if previous is None or quality < previous[0]:
            self.regions[region] = quality, score, value
        layer = min(key[:2] for key in self.regions)
        deepest = min(key[2] for key in self.regions if key[:2] == layer)
        eligible = [entry for key, entry in self.regions.items()
                    if key[:2] == layer and key[2] <= deepest + 1]
        selected = min(eligible, key=lambda entry: entry[0])
        return selected[1], selected[2]
