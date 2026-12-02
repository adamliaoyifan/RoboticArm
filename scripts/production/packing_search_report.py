#!/usr/bin/env python3
"""Judge the frozen four-case packing-search gate, separately from its owner.

The campaign owner checks capture, execution and teardown. Reuse its classifier;
this report adds fixed workload completeness, prefix identity and per-case product
thresholds. A bounded stop after three placements can pass the finite product
gate, but says nothing about physical capacity or population reliability.
"""
import argparse
import hashlib
import json
from pathlib import Path

import yaml

from qualification_campaign import CampaignError, classify_case, verify_inputs


CASE_LIMITS = {"original3": 3, "seed0": 10, "seed1": 10, "seed2": 10}


def read_json(path):
    value = json.loads(Path(path).read_text())
    if not isinstance(value, dict):
        raise ValueError("REPORT_OBJECT_REQUIRED:" + str(path))
    return value


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def profile_sequence(path):
    profile = yaml.safe_load(Path(path).read_text())
    return profile["spawner"]["sequence_ids"]


def analyze(contract_path, owner_path):
    contract, owner = read_json(contract_path), read_json(owner_path)
    result = dict(schema="packing-search-report-v1", verdict="FAIL", rules=[],
                  scope="four_fresh_cases_first_three_placements",
                  contract_sha256=sha256(contract_path), owner_sha256=sha256(owner_path),
                  owner_verdict=owner.get("verdict"), cases=[],
                  reliability="finite functional gate; no population estimate",
                  physical_capacity="not_evaluated")
    rules = result["rules"]
    binding = contract.get("packing_search", {})
    if (contract.get("schema") != "qualification-campaign-v1"
            or binding.get("schema") != "packing-search-contract-v1"):
        raise ValueError("REPORT_CONTRACT_SCHEMA")
    expected = contract.get("cases", [])
    if [case.get("id") for case in expected] != list(CASE_LIMITS):
        raise ValueError("REPORT_EXPECTED_CASE_SET")
    verify_inputs(contract.get("frozen_files"))
    if (owner.get("schema") != "qualification-campaign-result-v1"
            or owner.get("campaign_id") != contract.get("campaign_id")
            or owner.get("contract_sha256") != result["contract_sha256"]):
        raise ValueError("REPORT_OWNER_IDENTITY")
    if owner.get("verdict") != "PASS" or owner.get("reason") != "DECLARED_CASES_FINISHED":
        rules.append("REPORT_OWNER_INCOMPLETE")
    actual = owner.get("cases", [])
    if [case.get("id") for case in actual] != list(CASE_LIMITS):
        rules.append("REPORT_CASE_SET_INCOMPLETE")
    by_id = {case.get("id"): case for case in actual}
    for case in expected:
        name, limit = case["id"], CASE_LIMITS[case["id"]]
        row = dict(id=name, product_gate="not_evaluated", minimum_completed=3,
                   exploration_limit=limit, completed_boxes=None, rules=[])
        result["cases"].append(row)
        if name not in by_id:
            row["rules"].append("REPORT_CASE_MISSING:" + name)
            continue
        observed = by_id[name]
        try:
            evidence = Path(case["evidence"])
            if observed.get("argv") != case["argv"] or observed.get("evidence") != str(evidence):
                raise ValueError("REPORT_CASE_BINDING:" + name)
            baseline = Path(binding["baseline_profiles"][name])
            if str(baseline) not in contract["frozen_files"]:
                raise ValueError("REPORT_BASELINE_NOT_FROZEN:" + name)
            # Keep the archived original30 profile, changing only the driver's
            # cap. Regenerating a balanced10 workload reshuffles its first three.
            used_profile = evidence / "input_profile.yaml"
            if sha256(used_profile) != sha256(baseline):
                raise ValueError("REPORT_SEQUENCE_PREFIX_MISMATCH:" + name)
            if name != "original3":
                sequence = profile_sequence(used_profile)
                if not isinstance(sequence, list) or len(sequence) != 30:
                    raise ValueError("REPORT_ORIGINAL30_REQUIRED:" + name)
                row["sequence_prefix"] = sequence[:limit]
                if case["argv"][case["argv"].index("--box-count") + 1] != str(limit):
                    raise ValueError("REPORT_EXPLORATION_CAP:" + name)
            elif "--three-box" not in case["argv"]:
                raise ValueError("REPORT_ORIGINAL3_MODE")
            run = read_json(evidence / "manifest.json")
            driver = read_json(evidence / "driver/manifest.json")
            if run.get("box_count") != limit:
                raise ValueError("REPORT_EXPLORATION_CAP:" + name)
            classified = classify_case(evidence, observed["exit_code"])
            if name == "original3" and classified["classification"] != "product_success":
                raise ValueError("REPORT_ORIGINAL3_OUTCOME")
            for key, value in classified.items():
                if observed.get(key) != value:
                    raise ValueError("REPORT_OWNER_CASE_CONTRADICTION:" + name)
            completed = driver["completed_boxes"]
            if (len(completed) > limit
                    or any(type(box.get("index")) is not int or not 1<=box["index"]<=limit
                           or box.get("success") is not True for box in completed)
                    or [box.get("index") for box in completed] != sorted(set(box["index"] for box in completed))):
                raise ValueError("REPORT_COMPLETION_PREFIX_INVALID:" + name)
            row.update(classified)
            row["product_gate"] = "PASS" if len(completed) >= 3 else "FAIL"
            row["exploration"] = ("limit_reached" if len(completed) == limit
                                  else classified["stop_classification"])
            if row["product_gate"] == "FAIL":
                row["rules"].append("REPORT_FIRST3_INCOMPLETE:" + name)
        except (CampaignError, OSError, ValueError, KeyError, TypeError, IndexError) as error:
            row["rules"].append(str(error))
    rules.extend(rule for row in result["cases"] for rule in row["rules"])
    result["completed_product_cases"] = sum(row["product_gate"] == "PASS" for row in result["cases"])
    result["required_product_cases"] = 4
    if not rules and result["completed_product_cases"] == 4:
        result["verdict"] = "PASS"
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--contract", type=Path, required=True)
    parser.add_argument("--owner-result", type=Path,
                        help="Defaults to packing_search.owner_result in the frozen contract")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("report already exists; preserve original verdict")
    try:
        owner_path = args.owner_result or Path(read_json(args.contract)["packing_search"]["owner_result"])
        result = analyze(args.contract, owner_path)
    except (CampaignError, OSError, ValueError, KeyError, TypeError, IndexError, yaml.YAMLError) as error:
        result = dict(schema="packing-search-report-v1", verdict="FAIL",
                      rules=[str(error)], cases=[])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as stream:
        stream.write(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
