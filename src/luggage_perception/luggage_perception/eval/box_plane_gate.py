"""Score PR06 performance from paired PR00 summary.json directories.

Run box_plane_gate.py campaign.json --out report.json. Each of S and E in
campaign.json lists five rounds. Each round names base, parent, orin and
planning directories relative to the campaign. Set parent_fast=true for a
parent with fast output. Set external_input_loss=true for documented upstream
loss. Orin and planning are the synchronized candidate pair. Supply distinct
windows and verify clean builds, timestamps, S/E transitions and authorization
separately. This report only scores performance and observed identity errors.
"""
import argparse
import json
import math
from pathlib import Path
from statistics import median


ROLES = ("base", "parent", "orin", "planning")
UNKNOWN = "not_evaluated"


def stamps(summary, key):
    return {s for s in summary["stamps_ns"][key] if type(s) is int and s > 0}


def metrics(summary):
    counts = summary["counts"]
    return {
        **{k: counts[k] for k in ("YOLO", "O", "J", "D", "V")},
        "G": len(stamps(summary, "G")),
        "D_age_ms": summary["age_p95_ms"]["D"],
        "G_age_ms": summary["age_p95_ms"]["G"],
    }


def sufficient(values, single, fast):
    return (values["YOLO"] >= 30 and values["O"] >= 30 and
            (not single or (values["J"] >= 30 and values["D"] >= 20 and
                            (not fast or values["G"] >= 20))))


def compare(reference, candidate, single, fast):
    keys = ["YOLO", "O"]
    if single:
        keys.extend(["J", "D"])
        if fast:
            keys.append("G")
        if reference["V"] >= 20:
            keys.append("V")
    gates = {key: 100 * candidate[key] >= 95 * reference[key] for key in keys}
    if single:
        gates["D_age"] = candidate["D_age_ms"] * 10 <= reference["D_age_ms"] * 11
    return gates


def valid_age(value):
    return value is not None and math.isfinite(value) and value >= 0


def score_round(scene, windows, parent_fast=False, external_input_loss=False):
    single = scene == "S"
    values = {role: metrics(windows[role]) for role in ROLES}
    result = {"values": values, "status": UNKNOWN}
    for role, window in windows.items():
        if window["identity_errors"] or (not single and any(
                values[role][key] for key in ("G", "D", "V"))):
            return dict(result, status="fail", fatal=role)
    if external_input_loss or any(w["clock_jump"] or w["seconds"] != 30
                                  for w in windows.values()):
        return result
    base, parent, orin, planning = (values[r] for r in ROLES)
    if not sufficient(base, single, False) or not sufficient(parent, single, parent_fast):
        return result
    if not sufficient(orin, single, True) or (single and planning["G"] < 20):
        return dict(result, status="fail", fatal="candidate sample loss")
    if single and not all(valid_age(v["D_age_ms"]) for v in (base, parent, orin)):
        return result
    gates = {}
    for role, fast in (("base", False), ("parent", parent_fast)):
        for key, passed in compare(values[role], orin, single, fast).items():
            gates[f"{role}.{key}"] = passed
    result["gates"] = gates
    if single:
        joined = stamps(windows["orin"], "J")
        if len(joined) != orin["J"]:
            return result
        sent = stamps(windows["orin"], "G")
        received = stamps(windows["planning"], "G_with_tail")
        # The planning host need not receive the Orin-local trace.
        # Verify the delivered messages themselves, including the drain window.
        for stamp in stamps(windows["orin"], "G_with_tail") & received:
            left = windows["orin"].get("top_identity", {}).get(str(stamp))
            right = windows["planning"].get("top_identity", {}).get(str(stamp))
            if not left or not right:
                return result
            if left != right:
                return dict(result, status="fail", fatal="cross-host top identity",
                            stamp_ns=stamp)
        result["delivery"] = len(sent & received) / len(sent)
        gates["delivery"] = result["delivery"] >= 0.98
        for role in ("orin", "planning"):
            age = values[role]["G_age_ms"]
            if not valid_age(age):
                return result
            hits = joined & stamps(windows[role], "G_with_tail")
            ratio = len(hits) / len(joined)
            if role == "orin":
                ratio = min(ratio, windows[role]["ratios"]["G/J"])
            result[f"{role}.G/J"] = ratio
            gates[f"{role}.G/J"] = result[f"{role}.G/J"] >= 0.90
            gates[f"{role}.age"] = age <= 250
            gates[f"{role}.5Hz"] = values[role]["G"] >= 150
        result["7Hz"] = min(orin["G"], planning["G"]) >= 210
    result["status"] = "pass" if all(gates.values()) else "fail"
    return result


def aggregate(rounds):
    passed = sum(r["status"] == "pass" for r in rounds)
    if any("fatal" in r for r in rounds):
        status = "fail"
    elif len(rounds) != 5 or any(r["status"] == UNKNOWN for r in rounds):
        status = UNKNOWN
    else:
        status = "pass" if passed >= 4 else "fail"
    ranges = {}
    for role in ROLES:
        for key in ("YOLO", "O", "J", "D", "G", "V", "D_age_ms", "G_age_ms"):
            samples = [r["values"][role][key] for r in rounds]
            if samples and all(v is not None for v in samples):
                ranges[f"{role}.{key}"] = [min(samples), median(samples), max(samples)]
    for key in ("delivery", "orin.G/J", "planning.G/J"):
        if rounds and all(key in r for r in rounds):
            samples = [r[key] for r in rounds]
            ranges[key] = [min(samples), median(samples), max(samples)]
    return {"status": status, "passed": passed, "rounds": rounds,
            "min_median_max": ranges}


def evaluate(path):
    campaign = json.loads(path.read_text())
    report = {}
    seen = set()
    for scene in ("S", "E"):
        rounds = []
        for entry in campaign[scene]:
            windows = {}
            for role in ROLES:
                source = (path.parent / entry[role] / "summary.json").resolve()
                if source in seen:
                    raise ValueError(f"repeated window {source}")
                seen.add(source)
                windows[role] = json.loads(source.read_text())
            result = score_round(scene, windows, entry.get("parent_fast", False),
                                 entry.get("external_input_loss", False))
            rounds.append(dict(result, inputs=entry))
        report[scene] = aggregate(rounds)
    statuses = [report[s]["status"] for s in ("S", "E")]
    report["performance"] = ("fail" if "fail" in statuses else
                             UNKNOWN if UNKNOWN in statuses else "pass")
    report["V_retention"] = UNKNOWN
    results = report["S"]["rounds"]
    if report["S"]["status"] != UNKNOWN and len(results) == 5 and all(
            "base.V" in r.get("gates", {}) and "parent.V" in r["gates"]
            for r in results):
        kept = sum(r["gates"]["base.V"] and r["gates"]["parent.V"] for r in results)
        report["V_retention"] = "pass" if kept >= 4 else "fail"
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        report = evaluate(args.campaign)
    except (KeyError, ValueError, TypeError, OSError) as error:
        report = {"performance": UNKNOWN, "error": str(error)}
    try:
        encoded = json.dumps(report, indent=2, allow_nan=False)
    except ValueError as error:
        report = {"performance": UNKNOWN, "error": str(error)}
        encoded = json.dumps(report)
    with args.out.open("x") as output:
        output.write(encoded + "\n")
    return {"pass": 0, "fail": 1, UNKNOWN: 2}[report["performance"]]


if __name__ == "__main__":
    raise SystemExit(main())
