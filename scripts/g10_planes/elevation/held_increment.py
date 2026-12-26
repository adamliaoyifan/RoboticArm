"""One reserved optical exposure for the controlled S4 R08 fixture.

The second exposure lacks four pixels. Its right-station successor sees
the previously unsupported 20 mm cell at (39, 24) on the S0 grid. Each
initial request owns one opportunity to integrate the additional frame.
"""
from dataclasses import asdict
from pathlib import Path
from time import monotonic

import numpy as np

from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.surface import freeze
from .held_fixture import CAMERA, INNER, empty_map, integrate
from .held_views import _pixels, _support_frames, _view, support_calibration


def _receipts(rows):
    return [{k: v for k, v in row.items() if k != 'profile' and not k.endswith('_ms')}
            for row in rows]


def start_increment(directory, binary, *, pads):
    """Return the initial (snapshot, heights, frames) and a single-use resume function."""
    root = Path(directory)
    root.mkdir(parents=True)
    declared = empty_map(INNER)
    calibration = support_calibration(pads)
    frames = _support_frames(declared.source, pads, dropout=True)
    before = root/'initial'
    (raw, inputs), = integrate(before, binary, declared, [frames])
    initial = _view(before, 0, raw)

    def measured(path, snapshot, window, receipts):
        evidence = build_height_evidence(snapshot, start=declared.source,
            frames=window, receipts=receipts, calibration=calibration)
        (path/'evidence.json').write_bytes(freeze(asdict(evidence)))
        return snapshot, evidence, window

    (root/'calibration.json').write_bytes(freeze(asdict(calibration)))
    first = measured(before, initial, frames, inputs['receipts'])

    def resume(mode='fresh'):
        if mode not in ('fresh', 'unrelated'):
            raise ValueError('UNKNOWN_INCREMENT_MODE')
        start = monotonic()
        # Reserve before acquiring. An interrupted or rejected attempt cannot retry.
        try:
            with (root/'request.txt').open('x') as stream:
                stream.write(mode+'\n')
        except FileExistsError as error:
            raise ValueError('INCREMENT_ALREADY_CONSUMED') from error
        frame, = _support_frames(declared.source, pads, numbers=(4,))
        if mode == 'unrelated':
            # Same physical scene, upper right corner only, beyond every R08 footprint.
            v, u = np.divmod(frame['raw_indices'], CAMERA['width'])
            frame = _pixels(frame, (u >= 112) & (v <= 46))
        path = root/'increment'
        (prior, replay), (raw, added) = integrate(path, binary, declared, (frames, (frame,)))
        restored = _view(path, 0, prior)
        if (restored.source != initial.source or restored.volume != initial.volume
                or restored.surface.identity != initial.surface.identity
                or any((before/'0'/name).read_bytes() != (path/'0'/name).read_bytes()
                       for name in ('states.bin', 'sources.bin', 'columns.csv'))
                or _receipts(replay['receipts']) != _receipts(inputs['receipts'])):
            raise ValueError('INCREMENT_PRIOR_MISMATCH')
        snapshot = _view(path, 1, raw)
        receipt, = added['receipts']
        if (receipt['hit_keys'] <= 0
                or snapshot.source.last_integrated_stamp_ns <= initial.source.last_integrated_stamp_ns
                or snapshot.source.observed_revision != initial.source.observed_revision+1):
            raise ValueError('INCREMENT_NOT_OBSERVED')
        result = measured(path, snapshot, frames+(frame,), replay['receipts']+[receipt])
        (path/'result.json').write_bytes(freeze(dict(mode=mode, elapsed_s=monotonic()-start,
            before=asdict(initial.source), after=asdict(snapshot.source), added_frames=1,
            raw_points=receipt['raw_points'], hit_keys=receipt['hit_keys'])))
        return result

    return first, resume
