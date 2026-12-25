"""Recorded evaluation commands must run without a ROS installation."""
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[4]


def report(script, *arguments):
    env = dict(os.environ, PYTHONPATH=str(ROOT / "src/luggage_perception"))
    result = subprocess.run([sys.executable, str(ROOT / script), *arguments],
                            env=env, capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout)


def write_records(path, rows):
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    return path


def test_gate_recomputes_errors_and_excludes_fallback(tmp_path):
    box = dict(x=0., y=0., z=.8, width=.6, depth=.4, height=.2, yaw=0.)
    sample = dict(measured=box, gt=box, result=dict(ok=True))
    path = write_records(tmp_path / "trials.jsonl", [
        sample,
        dict(sample, measured=dict(box, x=.5)),
        dict(sample, diag=dict(source="gt_fallback")),
        dict(failure="FRAME_NOT_ALIGNED"),
    ])
    summary = report("scripts/detection_gt_gate_run.py", "--summarize-only", "--trials", path)
    assert summary["n_trials"] == 4
    assert summary["n_with_result"] == 2
    assert summary["n_gt_fallback"] == 1
    assert summary["pass_rate"] == .5
    assert json.loads((tmp_path / "summary.json").read_text())["summary"] == summary


def test_yolo_counts_unique_stamps_per_visual_and_separates_holds(tmp_path):
    files = []
    for visual in ("loafbrr", "vintage"):
        folder = tmp_path / visual
        folder.mkdir()
        files.append(write_records(folder / "trials.jsonl", [
            dict(image_stamp=1., raw_cargo=True, gt_iou=.9, gt_aligned=True),
            dict(image_stamp=1., raw_cargo=False),
            dict(image_stamp=2., raw_cargo=False, held=True),
            dict(image_stamp=3., raw_cargo=True, gt_iou=.1, gt_aligned=False),
        ]))
    cells = report("scripts/yolo_two_class_window.py", "--trials", *files)["cells"]
    assert [row["visual"] for row in cells] == ["loafbrr", "vintage"]
    for row in cells:
        assert row["n_hit_ratio"] == "2/3"
        assert row["n_gt_aligned"] == 1
        assert row["n_false_positive"] == 1
        assert row["n_held_rescue"] == 1
        assert row["inferred_hz"] == 1.


def test_recall_replays_epochs_and_counts_empty_clouds(tmp_path):
    raw = write_records(tmp_path / "raw.jsonl", [
        dict(generation=g, instance_id="box", detections=[]) for g in (1, 1, 2, 2)])
    frames = tmp_path / "detection_frames.json"
    frames.write_text(json.dumps([dict(n_cargo_points=n) for n in (0, 2, 0, 0)]))
    summary = report("src/luggage_perception/test/pf_r8_recall_capture.py", "--score", raw,
                     "--warmup", "1", "--detection-frames", frames)
    assert summary["settled_frames"] == 2
    assert summary["recall_raw"] == summary["recall_gate_bridged"] == 0.
    assert summary["no_cargo_frames"] == 3
