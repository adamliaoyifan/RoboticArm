"""Verify recorded pair and model receipts. A subset never counts as full Q."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from research.packing_newton.evaluation.integration import audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    with args.out.open('x') as stream:
        try:
            report = audit(args.run)
        except Exception as error:
            json.dump(dict(verified=False, reason=str(error)), stream)
            raise
        report['verified'] = True
        json.dump(report, stream, indent=2)
    print(json.dumps(report))


if __name__ == '__main__':
    main()
