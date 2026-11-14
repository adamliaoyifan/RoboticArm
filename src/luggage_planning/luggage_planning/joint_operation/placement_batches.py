"""A bounded cursor over one immutable, admitted placement pool.

No map read, candidate regeneration or geometry synthesis occurs here. The
request's global placement/native/branch/deadline caps remain authoritative.
"""


class PlacementCandidateCursor:
    def __init__(self, placements, batch_size):
        if type(batch_size) is not int or batch_size < 1:
            raise ValueError('POSITIVE_PLACEMENT_BATCH_SIZE_REQUIRED')
        self.placements = tuple(placements)
        if len({row.slot_id for row in self.placements}) != len(self.placements):
            raise ValueError('DUPLICATE_PLACEMENT_SLOT_ID')
        self.batch_size = batch_size
        self.offset = 0

    def next_batch(self):
        batch = self.placements[self.offset:self.offset+self.batch_size]
        self.offset += len(batch)
        return batch


def placement_stream(placements, batch_size, trace):
    cursor = PlacementCandidateCursor(placements, batch_size)
    while True:
        start = cursor.offset
        batch = cursor.next_batch()
        if not batch:
            return
        trace.append(('placement_batch', start, cursor.offset, len(cursor.placements),
                      'PINNED_MAP_SAME_REQUEST'))
        yield from batch
