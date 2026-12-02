"""Real CLI controls: synthetic receipts qualify the judge, never the product."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
REPORT = ROOT / "scripts/production/packing_search_report.py"
OWNER = ROOT / "scripts/production/qualification_campaign.py"
CONTROLS = ROOT / "scripts/validation/gate_controls.py"


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2) + "\n")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fixture(base, defect=None):
    """Every case gets complete synthetic consumer receipts and real profile bytes."""
    contract = dict(schema="qualification-campaign-v1", campaign_id="synthetic-controls",
                    frozen_files={}, cases=[], packing_search=dict(
                        schema="packing-search-contract-v1", baseline_profiles={},
                        owner_result=str(base / "owner.json")))
    owner = dict(schema="qualification-campaign-result-v1", campaign_id=contract["campaign_id"],
                 verdict="PASS", reason="DECLARED_CASES_FINISHED", cases=[])
    for name in ("original3", "seed0", "seed1", "seed2"):
        limit = 3 if name == "original3" else 10
        profile = dict(spawner=dict(sequence_ids=["a", "b", "c", "d", "e"] * 6))
        baseline = base / (name + "-baseline.yaml")
        baseline.parent.mkdir(parents=True, exist_ok=True)
        baseline.write_text(yaml.safe_dump(profile))
        contract["frozen_files"][str(baseline)] = digest(baseline)
        contract["packing_search"]["baseline_profiles"][name] = str(baseline)
        evidence = base / name
        evidence.mkdir()
        (evidence / "input_profile.yaml").write_bytes(baseline.read_bytes())
        argv = ["simulation.py", "--evidence", str(evidence), "--start"]
        argv += ["--three-box"] if limit == 3 else ["--box-count", str(limit)]
        contract["cases"].append(dict(id=name, evidence=str(evidence), argv=argv, timeout_s=27600))
        count = limit
        if defect == "bounded_after_three" and name == "seed2":
            count = 3
        if defect == "owner_complete_product_fail" and name == "seed1":
            count = 0
        bounded = count < limit
        outcome = "INCOMPLETE" if bounded else ("THREE_BOX_PASS" if limit == 3 else "BOX_LIMIT_REACHED")
        stop = "search_incomplete" if bounded else "experiment_limit"
        run = dict(capture_complete=True, missing=[], residuals_after=[], box_count=limit, outcome=outcome)
        driver = dict(capture_complete=True, completed_boxes=[dict(index=i+1, success=True) for i in range(count)],
                      stop_classification=stop)
        if name == "seed1":
            if defect == "capture_incomplete":
                run["capture_complete"] = False
            if defect == "prefix_changed":
                profile["spawner"]["sequence_ids"][0] = "wrong"
                (evidence / "input_profile.yaml").write_text(yaml.safe_dump(profile))
            if defect == "completion_prefix":
                driver["completed_boxes"][0]["index"] = 2
        write_json(evidence / "manifest.json", run)
        write_json(evidence / "driver/manifest.json", driver)
        owner["cases"].append(dict(id=name, evidence=str(evidence), argv=argv,
                                   exit_code=1 if bounded else 0,
                                   classification="bounded_sequence_stop" if bounded else "product_success",
                                   product_outcome=outcome, stop_classification=stop, completed_boxes=count))
    if defect == "missing_case":
        owner["cases"].pop()
    if defect == "owner_contradiction":
        owner["cases"][1]["completed_boxes"] = 999
    path = base / "contract.json"
    write_json(path, contract)
    owner["contract_sha256"] = digest(path)
    if defect == "owner_identity":
        owner["contract_sha256"] = "wrong"
    write_json(base / "owner.json", owner)
    return path


NEGATIVES = {
    "missing_case": "REPORT_CASE_SET_INCOMPLETE",
    "prefix_changed": "REPORT_SEQUENCE_PREFIX_MISMATCH:seed1",
    "capture_incomplete": "CASE_CAPTURE_INCOMPLETE",
    "owner_complete_product_fail": "REPORT_FIRST3_INCOMPLETE:seed1",
    "completion_prefix": "REPORT_COMPLETION_PREFIX_INVALID:seed1",
    "owner_contradiction": "REPORT_OWNER_CASE_CONTRADICTION:seed0",
    "owner_identity": "REPORT_OWNER_IDENTITY",
}


def create_controls(base):
    cases = []
    for name, defect in [("healthy", None), ("bounded_after_three", "bounded_after_three")]:
        path = fixture(base / name, defect)
        cases.append(dict(id=name, kind="healthy", input=str(path), expect=dict(exit_code=0, verdict="PASS")))
    for name, reason in NEGATIVES.items():
        path = fixture(base / name, name)
        cases.append(dict(id=name, kind="negative", input=str(path),
                          expect=dict(exit_code=1, verdict="FAIL", reason_contains=reason)))
    config = dict(schema="gate-controls-v1", command=["/usr/bin/python3", str(REPORT),
                  "--contract", "{input}", "--output", "{output}"],
                  tracked_files=[str(REPORT), str(OWNER)], cases=cases,
                  verdict_pointer="/verdict", reason_pointer="/rules")
    # Preserve every adapter receipt/profile as a dependency, not only config.
    config["tracked_files"] += [str(path) for path in sorted(base.rglob("*")) if path.is_file()]
    write_json(base / "controls.json", config)
    return base / "controls.json"


def test_real_cli_gate_controls(tmp_path):
    config = create_controls(tmp_path / "fixtures")
    output = tmp_path / "results"
    process = subprocess.run([sys.executable, str(CONTROLS), "--config", str(config), "--output", str(output)],
                             capture_output=True, text=True, timeout=40)
    assert process.returncode == 0, process.stdout + process.stderr
    result = json.loads((output / "result.json").read_text())
    assert result["passed"] is True
    assert len(result["cases"]) == 9


def test_existing_report_is_preserved(tmp_path):
    contract = fixture(tmp_path / "fixture")
    output = tmp_path / "report.json"
    output.write_text("original")
    process = subprocess.run([sys.executable, str(REPORT), "--contract", str(contract), "--output", str(output)],
                             capture_output=True, text=True, timeout=10)
    assert process.returncode == 2
    assert output.read_text() == "original"


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Generate durable synthetic real-CLI controls")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("fixture directory already exists")
    print(create_controls(args.output.resolve()))
