"""Progressive coverage of supplied measured poses; no new geometry or gates."""
from collections import deque


def group_placements_by_region(placements, region):
    """Index one frozen layer once, preserving input order and object identity.

    Call separately for floor and upper layers. Coverage, frontier and regional
    scheduling share these tuples; generated frontier poses do not mutate this
    measured-input index. Region classification may be expensive: do it once
    per member, not again for each contact/frontier visit.
    """
    groups = {}
    for placement in placements:
        groups.setdefault(region(placement), []).append(placement)
    return {key: tuple(members) for key, members in groups.items()}


def progressive_placements(placements):
    """Breadth-first spatial subdivision, with original order as stable tie.

    Select an existing pose nearest each partition's XY centre, then bisect the
    remaining poses along its longest extent. This visits interior depths and
    lateral positions before exhausting a boundary strip. Orientation/height
    remain exactly those of the input. O(n log^2 n) time, O(n) retained storage;
    computed once per measured region, not once per contact or native candidate.
    Compact/deep ranking still supplies the initial proposal and solution score.
    """
    pending = deque([list(enumerate(placements))])
    while pending:
        rows = pending.popleft()
        if not rows:
            continue
        points = [p.container_from_box.translation for _, p in rows]
        low = [min(p[a] for p in points) for a in (0, 1)]
        high = [max(p[a] for p in points) for a in (0, 1)]
        centre = [(a+b)/2 for a,b in zip(low, high)]
        chosen = min(range(len(rows)), key=lambda i:(sum(
            (points[i][a]-centre[a])**2 for a in (0, 1)), rows[i][0]))
        _, placement = rows.pop(chosen)
        yield placement
        axis = 0 if high[0]-low[0] >= high[1]-low[1] else 1
        rows.sort(key=lambda row:(row[1].container_from_box.translation[axis], row[0]))
        middle = len(rows)//2
        if middle:
            pending.append(rows[:middle])
        if rows[middle:]:
            pending.append(rows[middle:])
