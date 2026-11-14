"""Immutable generation selection and conservative query-memory accounting."""


def retained_generations(current, history, sessions):
    """Keep current/previous plus every same-epoch generation with a live lease.

    The registry expires sessions before calling this function. Selection never
    modifies a token or its original deadline.
    """
    previous = tuple(g for g in history
                     if g.identity.epoch == current.identity.epoch
                     and g.identity != current.identity)
    pinned = {identity for identity, _deadline in sessions.values()}
    return (current,) + tuple(g for index, g in enumerate(previous)
                              if index == 0 or g.identity in pinned)


def retained_query_bytes(generations):
    """Charge shared blocks once and reserve both dense planes per generation."""
    if not generations:
        return 0
    seen = set()
    size = 128*1024 + generations[0].owner_evidence_bytes
    for generation in generations:
        nx, ny, nz = generation.grid.shape
        size += 2*nx*ny*nz
        size += nx*ny*384 + 256*(len(generation.sensor_blocks)
            + len(generation.box_blocks) + len(generation.summary_values['label_distribution']))
        for block in generation.blocks:
            if id(block) not in seen:
                size += block.byte_size()
                seen.add(id(block))
                layout = block.distance_layout
                if id(layout) not in seen:
                    size += layout.byte_size()
                    seen.add(id(layout))
        if generation.surface_projection is not None:
            for tile in generation.surface_projection.tiles:
                if id(tile) not in seen:
                    size += 1024 + sum(a.nbytes for a in tile.fields.values())
                    seen.add(id(tile))
        if generation.distance_index is not None and id(generation.distance_index) not in seen:
            size += generation.distance_index.byte_size()
            seen.add(id(generation.distance_index))
    return size
