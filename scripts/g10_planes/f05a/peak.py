"""Unmodified directed native query, retaining every terminal verdict."""

from collections import Counter
import csv
import gzip
import json
from pathlib import Path
import numpy as np
import time
import resource

from luggage_msgs.msg import DetectionFrame
from luggage_packing.placement_query import placement_query
from luggage_packing.placement_volume_query import KnownFreeVolume, evidence_from_volume
from luggage_planning.placement_prior.requests import _placement_surface
from rclpy.serialization import deserialize_message
from snapshot import restore


def inputs():
    snap, surface = restore(Path("/input"), "/restore")
    dims = {}
    for name in "AB":
        box = deserialize_message(Path("/input", name).read_bytes(), DetectionFrame).box
        dims[name] = box.width, box.depth, box.height
    return snap, surface, dims


def enumerate_native(snap, dimensions):
    surface, _ = _placement_surface(snap.surface)
    verify = KnownFreeVolume(evidence_from_volume(snap.volume))
    stats = {}
    for name, dims in dimensions.items():
        start = time.monotonic()
        limit = 4 * np.prod(snap.volume.dimensions_xyz[:2]).item()
        result = placement_query(
            surface, dims, params=dict(top_n=limit, keep_rejected=limit), volume_verifier=verify
        )
        rows = result["candidates"]
        elapsed = time.monotonic() - start
        seen = set()
        with gzip.open(name + ".csv.gz", "wt", compresslevel=1) as stream:
            writer = csv.writer(stream)
            writer.writerow("id x y w h peak reason feasible volume".split())
            for row in rows:
                key = row["ix0"], row["iy0"], row["cells_x"], row["cells_y"]
                seen.add(key)
                writer.writerow(
                    [
                        row["candidate_id"],
                        *key,
                        row["support_layer_z"],
                        row["reason"],
                        row["feasible"],
                        verify(row) or "free",
                    ]
                )
        stats[name] = dict(
            count=len(rows),
            unique=len(seen),
            seconds=elapsed,
            accepted=sum(bool(r["feasible"]) for r in rows),
            reasons=Counter(r["reason"] for r in rows),
        )
        print(name, stats[name], flush=True)
    Path("peak_rss").write_text(str(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))
    Path("peak.json").write_text(json.dumps(stats))


if __name__ == "__main__":
    snapshot, _, sizes = inputs()
    enumerate_native(snapshot, sizes)
