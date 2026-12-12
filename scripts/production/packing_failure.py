#!/usr/bin/env python3
"""Index a packing archive, inspect stage coverage, or replay recorded positions."""
import argparse
import json
from pathlib import Path
import sys

from packing_cases import decision_records, import_case, inspect_case, write_result


def rank(case, args):
    from luggage_planning.joint_operation.decision_window import replay_native
    records = decision_records(case)
    windows = [dict(batch_index=r['batch_index'], window_sha256=r['window_sha256'],
                    native_order=r['native_order'], policy_order=replay_native(r),
                    original_dispatch=r['dispatched']) for r in records]
    return dict(schema='position-replay-v1', position_ranker='native',
                request_id=records[0]['request_id'], windows=windows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    ingest = commands.add_parser('import', help='write a new case index referencing the original files')
    ingest.add_argument('--run', required=True, type=Path)
    ingest.add_argument('--out', required=True, type=Path)
    inspect = commands.add_parser('inspect', help='verify files and display the recorded stage results')
    inspect.add_argument('--case', required=True, type=Path)
    replay = commands.add_parser('rank', help='reorder the complete decision windows offline')
    replay.add_argument('--case', required=True, type=Path)
    replay.add_argument('--out', required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == 'import':
            if args.out.resolve().is_relative_to(args.run.resolve()):
                raise ValueError('DERIVED_OUTPUT_INSIDE_SOURCE')
            report = import_case(args.run)
            write_result(args.out, 'case', report)
        else:
            report = inspect_case(args.case)
            if args.command == 'rank':
                if args.out.resolve().is_relative_to(Path(report['source'])):
                    raise ValueError('DERIVED_OUTPUT_INSIDE_SOURCE')
                report = rank(report, args)
                write_result(args.out, 'rank', report)
        print(json.dumps(report, sort_keys=True, allow_nan=False))
        return 0
    except (OSError, ValueError, EOFError, TypeError, RuntimeError, KeyError, IndexError, AttributeError) as error:
        print(json.dumps(dict(status='refused', error=str(error))), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
