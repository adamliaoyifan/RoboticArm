"""Replay the pre-retirement grid and store sequences in a separate interpreter."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = Path(__file__).parent / "fixtures/occ-structure-5feb1513.tar.xz"


def test_replay_matches_frozen_baseline(tmp_path):
    with tarfile.open(FIXTURE) as archive:
        archive.extractall(tmp_path, filter="data")
    expected = tmp_path / "master-reference"
    packaged_yaw = tmp_path / "master-yaw.json"
    yaw = Path(os.environ.get("OCC_YAW_EVIDENCE", packaged_yaw)).resolve()
    manifest = json.loads((expected / "MANIFEST.json").read_bytes())
    assert manifest["baseline"] == "5feb1513faf71e2be573cebf44943ffdd178c0a5"
    assert hashlib.sha256(packaged_yaw.read_bytes()).hexdigest() == manifest["yaw_sha256"]
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1",
               PYTHONPATH=".:src/luggage_perception/test:src/luggage_perception:"
                          "src/luggage_description:src/luggage_mapping:src/luggage_planning")
    completed = subprocess.run(
        [sys.executable, "scripts/occ_structure/compare_candidate.py",
         "--expected", str(expected), "--yaw", str(yaw)],
        cwd=str(ROOT), env=env, text=True, capture_output=True)
    assert completed.returncode == 0, completed.stdout + completed.stderr
