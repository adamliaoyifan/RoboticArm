#!/usr/bin/env python3
"""Summarize saved YOLO trials.jsonl files, one per visual, as JSON on stdout.

The first sample at each image stamp counts. Recorded ground-truth projections
stay attached to those frames. Temporal holds are scored separately.
"""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/luggage_perception"))
from luggage_perception.eval.yolo_window_stats import summarize_window  # noqa: E402


def summarize_trials(path):
    frames = []
    seen = set()
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            frame = json.loads(line)
            stamp = frame.get("image_stamp", frame.get("stamp"))
            if stamp is None or stamp in seen:
                continue
            seen.add(stamp)
            frame["image_stamp"] = stamp
            frames.append(frame)
    summary = summarize_window(frames)
    summary["visual"] = path.resolve().parent.name
    summary["gt_proj_error"] = frames[0].get("gt_proj_error") if frames else None
    summary["n_hit_ratio"] = "%d/%d" % (summary["n_raw_hit"], summary["n_frames"])
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=Path, nargs="+", required=True,
                        help="Recorded per-visual trials.jsonl files in reporting order")
    args = parser.parse_args(argv)
    print(json.dumps({"cells": [summarize_trials(path) for path in args.trials]},
                     indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
