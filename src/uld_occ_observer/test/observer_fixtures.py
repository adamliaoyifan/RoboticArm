"""Portable inputs for observer tests. See fixtures/history/README.md."""
import hashlib
import os
from pathlib import Path

import pytest

TEST = Path(__file__).resolve().parent
FIXTURES = TEST / "fixtures"
GEOMETRY = FIXTURES / "geometry_chamfer.yaml"
CONFIG = FIXTURES / "config_r0p02.yaml"


def pinned(name):
    path = FIXTURES / "history" / name
    assert hashlib.sha256(path.read_bytes()).hexdigest() == SHA256[name], path
    return path


def _s2_binary(name, override, common):
    if override in os.environ:
        return os.environ[override]
    if "OCC_S2_INSTALL" in os.environ:
        return str(Path(os.environ["OCC_S2_INSTALL"]) / "uld_occ_observer/lib/uld_occ_observer" / name)
    if common in os.environ:
        return os.environ[common]
    profile = os.environ.get("OBSERVER_PROFILE_CLI")
    return str(Path(profile).with_name(name)) if profile else ""


PROFILE = _s2_binary("observer_profile_cli", "OCC_S2_PROFILE_CLI", "OBSERVER_PROFILE_CLI")
NATIVE = _s2_binary("observer_eval_native", "OCC_S2_EVAL_NATIVE", "OBSERVER_EVAL_NATIVE")
NODE = _s2_binary("observer_node", "OCC_S2_NODE", "OCC_FS_NODE")


SHA256 = {
    "COVERAGE_S3.md": "30037f3a4a27c7cc0f05e2049b7b5041996fa2c2f6c0bb25621f1937d5bf7287",
    "scene_tf.yaml": "2521035e87d9ddb84eda0bdae46d4592abc5af4aba067ac233e3990c292bedb9",
    "fabricated_failure.json": "ce7235ab771b60e3a5813303e32020e29e278925a7ef44df9105134f4220337e",
    "dropped_identity_free_trace.jsonl": "8a38b3507422141efa6c8270da8b15122ce673477cafa90741b3159adb2ebe62",
    "footer_only.jsonl": "1ab448abff6748159011c5f2a2d8db2e419ae9d851b3c82b93cabc8e874dd01c",
    "COMMANDS.sh.txt": "a91a9120e5ffa99a345d6ccc750f4afcf7dac9e4c93e089b2e85f9759e5a13ae",
    "RESULTS.json": "aa9f0ce3985ec9dc7ca69791bda1d5a8dc2faf51835f6f0add3ede0ff74f9455",
    "recomputed_verdict.json": "23d8d55035f711996a5467ddd256d606c6191351c27d4b0c0e5ffa7dadbe5e4a",
    "hold-no_input-0.json": "d3733bced0f110863e67678956b0e709fb8357d36e08aebf38f37d6a63002ec0",
}


def historical_bundle(relative):
    """Only an entirely absent, unrequested campaign is optional."""
    supplied = os.environ.get("OCC_OBSERVER_HISTORY_ROOT")
    root = Path(supplied) if supplied is not None else TEST.parents[2] / "docs/status/evidence"
    path = root / relative
    strict = supplied is not None or os.environ.get("OCC_OBSERVER_HISTORY_STRICT")
    partial = path.name == "implementation_g4" and os.path.lexists(path.parent / "scoring_s3")
    if not strict and not partial and not os.path.lexists(path):
        pytest.skip(f"original archive unavailable: {relative} (see fixtures/history/README.md)")
    assert path.is_dir(), f"missing original observer archive: {path}"
    return path
