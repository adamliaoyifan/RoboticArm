"""Run in an isolated interpreter against the installed wheel."""

import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

import packing_newton
from packing_newton import cli, device
from packing_newton.drop import bottom_height


def run_cli(*args):
    command = Path(sys.executable).with_name("packing-newton")
    return subprocess.run(
        [command, *args], capture_output=True, text=True, timeout=20,
        env={**os.environ, "CUDA_VISIBLE_DEVICES": "-1"},
    )


@pytest.mark.parametrize("reason", ["missing_package", "version_mismatch"])
def test_broken_installation(reason, monkeypatch, capsys):
    installed = device.metadata.version

    def broken(name):
        if name != "newton":
            return installed(name)
        if reason == "missing_package":
            raise device.metadata.PackageNotFoundError(name)
        return "0.0.1"

    monkeypatch.setattr(device.metadata, "version", broken)
    monkeypatch.setattr(sys, "argv", ["packing-newton", "probe"])
    assert cli.main() == 1
    output = json.loads(capsys.readouterr().err)
    assert output["reason"] == reason
    assert "newton" in output["detail"]


def test_no_cpu_fallback(tmp_path):
    manifest = Path(packing_newton.__file__).with_name("n1.json")
    out = tmp_path / "live"
    result = run_cli("verify", "N1", "--manifest", manifest, "--out", out)
    assert result.returncode == 1
    assert json.loads((out / "result.json").read_text())["reason"] == "cuda_unavailable"
    assert not list(out.glob("*.npz"))


def test_reject_reduced_workload_and_protect_evidence(tmp_path):
    manifest = tmp_path / "short.json"
    manifest.write_text('{"steps": 0}')
    out = tmp_path / "live"
    for _ in range(2):
        result = run_cli("verify", "N1", "--manifest", manifest, "--out", out)
        assert result.returncode == 1
        assert json.loads((out / "result.json").read_text())["reason"] == "manifest_mismatch"
    assert "FileExistsError" in result.stderr


def test_lowest_corner_for_cube_on_edge():
    angle = np.pi / 4
    pose = np.array([[0, 0, 0.05, 0, np.sin(angle / 2), 0, np.cos(angle / 2)]])
    assert bottom_height(pose, 0.10)[0] == pytest.approx(0.05 - 0.05 * np.sqrt(2))


@pytest.mark.parametrize(
    "times, peak, verdict",
    [
        ([5.0] * 5, 8192, "passed"),
        ([5.1] * 5, 8192, "failed"),
        ([5.0] * 5, 8193, "failed"),
        ([1.0] * 4 + [1.4], 10, "not_evaluated"),
        ([1.0] * 5, None, "not_evaluated"),
    ],
)
def test_timing_gate(times, peak, verdict):
    from packing_newton.measure import assess

    manifest = json.loads(Path(packing_newton.__file__).with_name("n1.json").read_text())
    samples = [{"batch_s": t, "sampled_process_peak_mib": peak, "pool_high_bytes": 512} for t in times]
    assert assess(samples, manifest["performance"])["verdict"] == verdict


def test_pool_peak_between_samples_cannot_pass():
    from packing_newton.measure import assess

    limits = json.loads(Path(packing_newton.__file__).with_name("n1.json").read_text())["performance"]
    samples = [dict(batch_s=1., sampled_process_peak_mib=512, pool_high_bytes=512)
               for _ in range(limits["samples"])]
    samples[0]["pool_high_bytes"] = limits["max_gpu_bytes"]
    assert assess(samples, limits)["verdict"] == "passed"
    samples[0]["pool_high_bytes"] += 1
    assert assess(samples, limits)["verdict"] == "failed"
