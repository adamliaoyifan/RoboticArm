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


def interleave_candidate_streams(streams, chunk_size, trace):
    """Give each ordered placement one directed-contact round before refinements.

    Streams are bounded by the request's retained placement count. This changes
    neither membership nor the global native cap and never fabricates a target.
    """
    pending = [iter(stream) for stream in streams]
    round_index = 0
    while pending:
        trace.append(('placement_contact_pass',round_index,len(pending),
                      'ALTERNATE_CONTACTS_DEFERRED_WITHIN_SAME_NATIVE_CAP'))
        next_pending = []
        for stream in pending:
            exhausted = False
            for _ in range(chunk_size):
                try:
                    value = next(stream)
                except StopIteration:
                    exhausted = True
                    break
                yield value
            if not exhausted:next_pending.append(stream)
        pending = next_pending
        round_index += 1
