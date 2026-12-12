"""Command line for the installed packing-newton wheel."""

import argparse
import hashlib
import json
import sys
from pathlib import Path
from time import perf_counter

from .device import Rejection, probe


def verify(args, report):
    raw = args.manifest.read_bytes()
    report["manifest_sha256"] = hashlib.sha256(raw).hexdigest()
    if raw != Path(__file__).with_name("n1.json").read_bytes():
        raise Rejection("manifest_mismatch", "pass the n1.json shipped with this release")
    spec = json.loads(raw)
    (args.out / "input.json").write_bytes(raw)
    report["runtime"] = probe(spec["device"])

    import numpy as np
    import warp as wp

    wp.config.log_level = wp.LOG_INFO  # Record compiled and cached module timings.
    from .drop import run_case

    report["backend"] = spec["solver"]
    report["cases"] = []
    with wp.ScopedDevice(spec["device"]):
        for case in spec["schedule"]:
            report["stage"] = case["id"]
            result, positions = run_case(spec, case, args.out)
            report["cases"].append(result)
            if case["id"] == "batch":
                reference = positions
            if case["id"] == "perturbed":
                delta = np.linalg.norm(positions - reference, axis=2)
                result["max_drift_m"] = delta.max(axis=0).tolist()
                if not np.isclose(delta[0, 0], case["world0_x_m"]):
                    result["failures"].append("missing_perturbation")
                if np.max(delta[:, 1:]) > spec["max_other_world_drift_m"]:
                    result["failures"].append("world_coupling")
            if result["failures"]:
                raise Rejection(result["failures"][0], case["id"])
    report["stage"] = "complete"


def main():
    parser = argparse.ArgumentParser(prog="packing-newton")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("probe").add_argument("--device", default="cuda:0")
    check = commands.add_parser("verify")
    check.add_argument("target", choices=["N1", "N2", "N3", "N4", "N6"])
    check.add_argument("--manifest", type=Path, required=True)
    check.add_argument("--out", type=Path, required=True)
    from .episodes.cli import add_commands, run
    add_commands(commands)
    from .evaluation.shard import configure, evaluate
    configure(commands)
    commands.add_parser("cell").add_argument("--world", required=True)
    args = parser.parse_args()
    if args.command == "cell":
        from .cell import serve
        return serve(args.world)
    if args.command == "evaluate":
        return evaluate(args)
    if args.command in ("episode", "task"):
        return run(args)
    start = perf_counter()
    report = {"command": sys.argv, "passed": False, "stage": "preflight"}
    output = None
    try:
        if args.command == "probe":
            report["runtime"] = probe(args.device)
        else:
            args.out.mkdir(parents=True)
            output = args.out / "result.json"
            if args.target == "N2":
                from .policy.verify import verify_policy
                verify_policy(args, report)
            elif args.target == "N3":
                from .physics.verify import verify_n3
                verify_n3(args, report)
            elif args.target == "N4":
                from .sensors.handoff import verify_n4
                verify_n4(args, report)
            elif args.target == "N6":
                from .arm import verify as verify_arm
                report.update(verify_arm(args.manifest, args.out))
            else:
                verify(args, report)
        report["passed"] = True
    except Rejection as error:
        report.update(reason=error.reason, detail=str(error))
    except ModuleNotFoundError as error:
        report.update(reason="missing_package", detail=str(error))
    except Exception as error:
        report.update(reason=type(error).__name__, detail=str(error))
    report["elapsed_s"] = perf_counter() - start
    if output:
        output.write_text(json.dumps(report, indent=2) + "\n")
        print(output)
    if not report["passed"] or not output:
        diagnostic = {k: v for k, v in report.items() if k != "cases"}
        print(json.dumps(diagnostic), file=sys.stderr if not report["passed"] else sys.stdout)
    return 0 if report["passed"] else 1
