"""Offline measurements with no access to the F06A reference tables."""
import hashlib
import json
from pathlib import Path
from time import monotonic_ns

import yaml
from rclpy.serialization import deserialize_message

from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_msgs.msg import DetectionFrame
from luggage_planning.placement_prior.plane_study import (
    _evaluate, rank, select_plane, study_plane,
)
from counterfactual import revise
from replay import encode
from snapshot import restore


def fingerprint(ranked):
    rows = [encode(p) for p in ranked]
    text = json.dumps(rows, sort_keys=True, default=lambda v: v.item(), allow_nan=False)
    return hashlib.sha256(text.encode()).hexdigest()


def main():
    base = Path('/input')
    assert not Path('/reference').exists()
    assert not (Path.home() / 'RoboticArm-master').exists()
    assert not (base / 'reference').exists()
    snap, surface = restore(base, '/restore')
    native_ns = int(Path('native_ns').read_text())
    padding = yaml.safe_load((base / 'attachment.yaml').read_text())['planar_padding_m']
    sizes = {}
    for case in 'AB':
        box = deserialize_message((base / case).read_bytes(), DetectionFrame).box
        sizes[case] = (box.width, box.depth, box.height)
    with Path('measurements.jsonl').open('x', buffering=1) as log:
        def save(key, ns, source, **fields):
            record = dict(group=key, ns=ns, map_id=source.content_sha256, **fields)
            print(json.dumps(record, allow_nan=False), file=log)

        save('restore', native_ns, snap.source, size=(base / 'map.checkpoint').stat().st_size)
        for name, plane_id in [('P3', 3), ('P1', 1), ('paired26', 3), ('stress47', 3)]:
            selected = select_plane(surface, plane_id)
            current = snap if name in ('P3', 'P1') else revise(snap, base, name)
            if current is not snap:
                plane = estimate_plane(surface, snap.volume, plane_id)
            for case, dims in sizes.items():
                start = monotonic_ns()
                if current is snap:
                    study = study_plane(current, selected, dims, padding_m=padding)
                    ranked, shortlist = study.ranked, study.shortlist
                else:
                    _, _, proposals = _evaluate(current, surface, plane, dims, padding, None)
                    ranked, shortlist = rank(proposals, 8)
                elapsed = monotonic_ns() - start
                save(f'{name}-{case}', elapsed, current.source,
                     count=len(ranked), digest=fingerprint(ranked), dimensions=dims,
                     shortlist=[p.window.key for p in shortlist])


if __name__ == '__main__':
    main()
