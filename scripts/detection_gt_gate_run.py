#!/usr/bin/env python3
"""Recompute the pickup detection gate from saved trial records.

Use --summarize-only --trials PATH to write summary.json next to the JSONL.
Only measured detections count. Ground-truth fallbacks remain failures.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "src", "luggage_perception"))
from luggage_perception.eval.detection_gate_sampling import summarize_trial_records  # noqa: E402

POSE_NAME = "pickup_observe"

OUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..",
    "docs", "status", "evidence", "detection_gt_gate")


def load_trial_records(trials_path):
    records = []
    with open(trials_path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            records.append(json.loads(line))
    return records


def write_summary(summary_path, config, records):
    summary = summarize_trial_records(records)
    if "segmenter_backend" in config:
        summary["segmenter_backend"] = config["segmenter_backend"]
    payload = dict(config)
    payload["summary"] = summary
    with open(summary_path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summarize-only", action="store_true", required=True,
                        help="Rebuild summary.json from saved trials")
    parser.add_argument("--trials", default=os.path.join(OUT_DIR, "trials.jsonl"),
                        help="Path to the saved JSONL file")
    args = parser.parse_args(argv)
    records = load_trial_records(args.trials)
    config = {
        "pose": POSE_NAME,
        "n_trials": len(records),
        "note": "summarize-only; records may predate driver fixes",
    }
    summary_path = os.path.join(os.path.dirname(args.trials), "summary.json")
    summary = write_summary(summary_path, config, records)
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
