"""Exercise the optional IKFast audit through its public CMake inputs."""
from pathlib import Path
import subprocess

import pytest


SOURCE = Path(__file__).parent / "diagnostics" / "step0_ikfast"


def configure(build, *options):
    return subprocess.run(
        ["cmake", "-S", str(SOURCE), "-B", str(build), *options],
        capture_output=True, text=True,
    )


def test_default_build_needs_no_solver(tmp_path):
    result = configure(tmp_path, "-DCMAKE_DISABLE_FIND_PACKAGE_LAPACK=TRUE")
    assert result.returncode == 0, result.stderr
    subprocess.run(["cmake", "--build", str(tmp_path)], check=True)


@pytest.mark.parametrize("missing", ["IKFAST_HEADER", "IKFAST_SOURCE"])
def test_explicit_audit_requires_both_inputs(tmp_path, missing):
    header = tmp_path / "ikfast.h"
    solver = tmp_path / "solver.cpp"
    header.touch()
    solver.touch()
    inputs = {"IKFAST_HEADER": tmp_path, "IKFAST_SOURCE": solver}
    del inputs[missing]
    result = configure(tmp_path / "build", *(f"-D{k}={v}" for k, v in inputs.items()))
    assert result.returncode != 0
    assert "IKFast" in result.stderr
