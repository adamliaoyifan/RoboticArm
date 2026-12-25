#!/usr/bin/env python3
"""Evaluate preserved prior cycle artifacts without changing original evidence.

This reports individual unscored motion/OCC coverage, not the six-run F3 gate.
"""
import argparse
import json
from pathlib import Path


def summarize_prior_rehearsal(trials, expected_count):
    """Require every requested cycle; interruption must not shorten the gate."""
    if type(expected_count) is not int or expected_count < 1:
        raise ValueError("expected_count must be a positive integer")
    cases = [summarize_prior_cycle(trial) for trial in trials]
    count_matches = len(cases) == expected_count
    return {
        "scope": "unscored prior functional rehearsal",
        "scored": False,
        "expected_count": expected_count,
        "observed_count": len(cases),
        "count_matches": count_matches,
        "functional_rehearsal_passed": count_matches and all(
            case["functional_cycle_passed"] for case in cases),
        "cases": cases,
        "f3_campaign": "not_evaluated",
        "performance": "not_evaluated",
    }


def summarize_prior_cycle(trial):
    extras = trial.get("extras") or {}
    selector = extras.get("selector") or {}
    probe = selector.get("probe") or {}
    prior = extras.get("placement_prior") or {}
    integration = extras.get("integrate") or {}
    submitted = extras.get("submitted_legs") or []
    planned = trial.get("segments_planned")
    before = integration.get("expected_map_revision")
    after = integration.get("resulting_map_revision")
    admitted = probe.get("admitted_map_revision")
    validated = probe.get("validated_map_revision")
    checks = {
        "prior_adopted": prior.get("adopted") is True and bool(prior.get("candidate_id")),
        "measured_pick_authorized": (extras.get("authorized_pick") or {}).get("authorized") is True,
        "route_verified": (probe.get("mode") == "verify" and probe.get("verified") == 1
                           and probe.get("reason") == "OK" and probe.get("unavailable") == 0
                           and bool(probe.get("certification_id"))
                           and type(admitted) is int and admitted == validated
                           and selector.get("winner_method") == "route-graph"),
        "all_submitted_legs_succeeded": (type(planned) is int and planned > 0
            and trial.get("segments_succeeded") == planned and len(submitted) == planned
            and all(leg.get("ok") is True for leg in submitted)),
        "placement_returned_without_failure": trial.get("fail_code") == "" and trial.get("place_state") == "HOME",
        "payload_retained": trial.get("vac_attach") is True and trial.get("lost_payload") is False,
        "placement_inside_and_settled": (trial.get("inside_inner_box") is True
            and (extras.get("verify") or {}).get("settled") is True),
        "measured_map_confirmed": (extras.get("map_confirmation") or {}).get("confirmed") is True,
        "measured_height_confirmed": integration.get("occupancy_height_ok") is True,
        "map_revision_advanced": (integration.get("success") is True
            and type(before) is int and type(after) is int and after > before),
    }
    return {
        "scope": "single unscored prior motion and measured occupancy cycle",
        "scored": False,
        "functional_cycle_passed": all(checks.values()),
        "checks": checks,
        "f3_campaign": "not_evaluated",
        "performance": "not_evaluated",
        "limitations": ["No repeated-case reliability verdict",
                        "No independent zero-contact campaign verdict",
                        "No hardware plan-only acceptance verdict"],
        "candidate_id": prior.get("candidate_id"),
        "certificate_id": probe.get("certification_id"),
        "diagnostic_gt": {key: trial.get(key) for key in ("err_xy", "err_z", "roll", "pitch", "drift")},
        "map": {key: integration.get(key) for key in ("expected_map_revision", "resulting_map_revision",
                  "footprint_hits", "occupancy_height_m", "coverage")},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    reports = [summarize_prior_cycle(json.loads(line))
               for line in args.trials.read_text().splitlines() if line.strip()]
    result = {"source": str(args.trials), "cases": reports,
              "f3_campaign": "not_evaluated", "performance": "not_evaluated"}
    with args.output.open("x") as handle:
        json.dump(result, handle, indent=2)
        handle.write("\n")
    print(json.dumps({"cases": len(reports),
                      "functional_cycles_passed": sum(r["functional_cycle_passed"] for r in reports),
                      "f3_campaign": "not_evaluated"}))
    return 0 if reports and all(r["functional_cycle_passed"] for r in reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
