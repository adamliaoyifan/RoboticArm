"""Offline worker. The historical scoring tables are not mounted in this process."""
from collections import Counter
import csv
from dataclasses import asdict
import gzip
import json
from pathlib import Path
from time import monotonic_ns
import resource

import numpy as np
from rclpy.serialization import deserialize_message
from luggage_msgs.msg import DetectionFrame
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_planning.placement_prior.plane_study import (
    _evaluate, rank, select_plane, study_plane,
)
from snapshot import restore
from counterfactual import revise


def encode(proposal):
    data = asdict(proposal)
    if not proposal.window.depth_up:
        data['window'].pop('depth_up')
    return dict(data, id=proposal.window.key, headings_deg=proposal.headings_deg)


def run(base, executable, padding):
    snap, surface = restore(base, executable)
    summary = {}
    sizes = {}
    for case in 'AB':
        box = deserialize_message((base / case).read_bytes(), DetectionFrame).box
        sizes[case] = (box.width, box.depth, box.height)
    fields = ('id', 'angle', 'x', 'y', 'coverage', 'measured', 'margin_m', 'contact',
              'contact_margin_m', 'production_accepted', 'production_reason', 'nominal_block',
              'penetration_columns', 'release_block', 'approach_block', 'reason')
    for name, plane_id in [('P3', 3), ('P1', 1), ('paired26', 3), ('stress47', 3)]:
        selected = select_plane(surface, plane_id)
        # Never relabel any inferred or revised cell as measured support.
        plane = estimate_plane(surface, snap.volume, plane_id)
        current = snap if name in ('P3', 'P1') else revise(snap, base, name)
        np.savez_compressed(name + '-masks.npz', band=plane.band_mask, holes=plane.mask4,
                            conflicts=plane.conflict, tops=surface.surface_z_container)
        for case, dims in sizes.items():
            key = name + '-' + case
            stats = Counter()
            start = monotonic_ns()
            with gzip.open(key + '-windows.csv.gz', 'wt', compresslevel=1) as stream:
                writer = csv.DictWriter(stream, fields)
                writer.writeheader()

                def trace(window, values, reason):
                    stats[str(window.angle) + '/' + (reason or 'passed')] += 1
                    writer.writerow(dict(id=window.key, angle=window.angle, x=window.x, y=window.y,
                                         **values, reason=reason))

                if current is snap:
                    study = study_plane(current, selected, dims, padding_m=padding, on_window=trace)
                    bottom, digest = study.bottom_z_m, study.envelope_digest
                    ranked, shortlist = study.ranked, study.shortlist
                else:
                    bottom, digest, proposals = _evaluate(current, surface, plane, dims, padding, trace)
                    ranked, shortlist = rank(proposals, 8)
            counts = Counter(yaw for p in ranked for yaw in p.headings_deg)
            entry = dict(case=key, selection=asdict(selected), collision_map=current.source.content_sha256,
                         envelope=digest, dimensions=dims, bottom=bottom, reference=plane.reference_z_m,
                         peak_to_valley_mm=plane.peak_to_valley_mm, padding=padding, reasons=stats,
                         counts={str(yaw): counts[yaw] for yaw in (0, 90, 180, 270)},
                         shortlist=[p.window.key for p in shortlist], truncated=len(ranked) > len(shortlist))
            Path(key + '-rank.json').write_text(json.dumps(dict(entry, ranked=list(map(encode, ranked))),
                                                           default=lambda v: v.item()))
            entry.update(seconds=(monotonic_ns()-start)/1e9, rss_kib=resource.getrusage(0).ru_maxrss)
            summary[key] = entry
            print(key, entry['counts'], entry['seconds'], flush=True)
            Path('summary.json').write_text(json.dumps(summary, indent=2, default=lambda v: v.item()))


if __name__ == '__main__':
    import yaml
    run(Path('/input'), '/restore', yaml.safe_load(Path('/input/attachment.yaml').read_text())['planar_padding_m'])
