"""Record one CPU-only Newton session for offline replay."""

import argparse
import json
from pathlib import Path

from packing_newton.devices import FAULTS, SimulationController


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--fault", choices=FAULTS)
    args = parser.parse_args()
    case = json.loads(args.case.read_bytes())
    args.out.mkdir(parents=True)
    result = SimulationController(args.world).execute(case, fault=args.fault)
    (args.out / "control.json").write_text(json.dumps(result, allow_nan=False))
    print(json.dumps({k: result[k] for k in ("world", "ok", "reason", "holding", "clock_s")}))
    return 0 if result["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
