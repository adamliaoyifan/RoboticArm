#!/usr/bin/env python3
"""PF-R8 A4 accepted-detection recall from saved raw.jsonl rows.

Replay the temporal gate using the recorded accepted flags. If available,
pass the matching detection_frames.json to also count empty cargo frames.

Settled frames: frames carrying a non-empty instance_id at least
``--warmup`` (default 5, gate4 WARMUP_FRAMES) frames after an instance
change. Reported metrics:

- ``recall_raw``: settled frames with >=1 accepted in-region cargo
  detection / settled frames (A4-2 numerator without the hold).
- ``recall_gate_bridged``: same numerator after replaying the repaired
  DetectionTemporalGate over the stream; held frames count as accepted
  (the hold's designed bridge; A4-1's k<=2 derivation).
- ``max_miss_run``: longest run of consecutive settled frames with no
  accepted detection, pre-gate (A4-1 bar: <= 2).
- ``production_agreement``: fraction of cargo detections where the live
  segmenter's own annotation (post-change stacks only) matches this
  script's classification.
"""

import argparse
import json
from pathlib import Path

import numpy as np


def score_rows(rows, warmup=5, window=5, min_ratio=0.5):
    """Score captured rows; returns the summary dict (see module docstring)."""
    from luggage_perception.detection_temporal_gate import DetectionTemporalGate

    settled = []
    last_key = None
    since_change = None
    for row in rows:
        key = (row.get("generation"), row.get("instance_id"))
        if key != last_key:
            last_key = key
            since_change = 0
        else:
            since_change += 1
        row["settled"] = bool(row.get("instance_id")) and since_change >= warmup
        # Raw recall counts only live detector hits; held boxes are the
        # gate's bridge and are scored separately via the gate replay.
        row["accepted_present"] = any(
            d.get("accepted") and not d.get("held")
            for d in row.get("detections", [])
            if int(d.get("label", -1)) == 2)
        if row["settled"]:
            settled.append(row)

    # Gate replay over the FULL stream (instance epochs reset the gate the
    # way the live node does on /luggage/current_box changes). No RGB was
    # recorded, so every frame feeds a constant image = the documented
    # no-scene-change signal; epoch resets carry the spawn-change duty.
    gate = DetectionTemporalGate(window_size=window, min_positive_ratio=min_ratio)
    agreement = [0, 0]
    last_epoch = None
    for row in rows:
        epoch = (row.get("generation"), row.get("instance_id"))
        if epoch != last_epoch:
            gate.reset()
            last_epoch = epoch
        dets = [dict(d) for d in row.get("detections", [])]
        for det in dets:
            if ("production_accepted" in det
                    and int(det.get("label", -1)) == 2):
                agreement[0] += int(
                    bool(det["production_accepted"]) == bool(det["accepted"]))
                agreement[1] += 1
        labels = np.zeros((int(row.get("image_height") or 480),
                           int(row.get("image_width") or 640)), dtype=np.uint8)
        rgb = np.full(
            (int(row.get("image_height") or 480),
             int(row.get("image_width") or 640), 3), 128, dtype=np.uint8)
        _, _, stats = gate.apply(labels, dets, rgb)
        row["gate_held"] = bool(stats["held"])
        row["gate_accepted"] = bool(stats["accepted_cargo"])

    n_settled = len(settled)
    n_accepted = sum(1 for r in settled if r["accepted_present"])
    n_gate = sum(1 for r in settled
                 if r["accepted_present"] or r["gate_held"])
    max_run = 0
    run = 0
    for r in settled:
        if r["accepted_present"]:
            run = 0
        else:
            run += 1
            max_run = max(max_run, run)
    return {
        "frames": len(rows),
        "settled_frames": n_settled,
        "recall_raw": (n_accepted / n_settled) if n_settled else None,
        "recall_gate_bridged": (n_gate / n_settled) if n_settled else None,
        "max_miss_run": max_run,
        "production_agreement": (
            agreement[0] / agreement[1]) if agreement[1] else None,
        "production_matched": agreement[1],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--score", required=True, type=Path, help="Saved raw.jsonl")
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--detection-frames", type=Path, help="Matching detection_frames.json")
    args = parser.parse_args()
    with args.score.open(encoding="utf-8") as handle:
        rows = [json.loads(line) for line in handle if line.strip()]
    summary = score_rows([r for r in rows if isinstance(r, dict)], warmup=args.warmup)
    if args.detection_frames:
        frames = json.loads(args.detection_frames.read_text(encoding="utf-8"))
        summary["no_cargo_frames"] = sum(1 for frame in frames if frame["n_cargo_points"] == 0)
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
