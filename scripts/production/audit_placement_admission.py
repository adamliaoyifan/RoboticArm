#!/usr/bin/env python3
"""Audit an explicit finite domain using archived measured production inputs.

Output is diagnostic, not an assertion of continuous completeness or capacity.
The exact domain, full binding identities and per-pair verdict matrix are kept.
"""
import argparse
import json
from pathlib import Path

from luggage_planning.joint_operation.admission_audit import run_audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--store', type=Path, required=True)
    parser.add_argument('--domain', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--max-calls', type=int, required=True)
    parser.add_argument('--max-seconds', type=float, default=3600.)
    args = parser.parse_args()
    try:
        code, result = run_audit(args.store, args.domain, args.output,
            max_calls=args.max_calls,max_seconds=args.max_seconds)
    except (ValueError, TypeError, KeyError, OSError) as error:
        print(json.dumps(dict(status='fail',error_type=type(error).__name__,error=str(error))))
        return 2
    print(json.dumps(result,sort_keys=True))
    return code


if __name__=='__main__':
    raise SystemExit(main())
