#!/usr/bin/env python3
"""Index a packing archive, inspect stage coverage, or replay recorded positions."""
import argparse
from dataclasses import asdict, dataclass
import math
import json
from pathlib import Path
import sys

from packing_cases import decision_records, import_case, inspect_case, write_result
from packing_cases.archive import canonical, sha


@dataclass(frozen=True)
class VectorWindow:
    """W contains public evaluation vectors and no production schedule or grasps."""
    request_id: str
    batch_index: int
    observation: object
    positions: tuple
    window_sha256: str
    native_order: tuple


def vector_windows(path):
    from luggage_planning.joint_operation.position_ranking import PositionObservation, RankedPosition
    values = json.loads(path.read_bytes())
    if (values['features'] != 'position-v1' or values['normalization'] != 'identity-v1'
            or values['dtype'] != 'float32' or not values['geometry']
            or values['columns'] != ['x_container_m', 'y_container_m', 'z_container_m', 'swapped_xy']):
        raise ValueError('UNSUPPORTED_POSITION_VECTORS')
    observation = PositionObservation(geometry_hash=values['geometry'], search_mode='batched')
    for index, data in enumerate(values['windows'], start=1):
        ids, features, valid = data['ids'], data['features'], data['valid']
        if (len(ids) != len(features) or len(ids) != len(valid)
                or not all(isinstance(pid, str) and pid for pid in ids) or len(set(ids)) != len(ids)):
            raise ValueError('INVALID_VECTOR_IDS')
        positions = []
        for pid, row, keep in zip(ids, features, valid):
            if type(keep) is not bool:
                raise ValueError('INVALID_VECTOR_MASK')
            if not keep:
                continue
            if (len(row) != 4 or row[3] not in (0, 1)
                    or not all(type(n) in (int, float) and math.isfinite(n) for n in row)):
                raise ValueError('INVALID_VECTOR_FEATURE')
            key = tuple(row[:3]), 'dwh' if row[3] else 'wdh', ()
            positions.append(RankedPosition(pid, key, (), len(positions), '', ()))
        digest = sha(canonical([index, values['geometry'], ids, features, valid]))
        yield VectorWindow('held-out-vectors', index, observation, tuple(positions),
                           digest, tuple(p.position_id for p in positions)), None


def rank(args):
    from luggage_planning.joint_operation.decision_window import ranking_window
    from luggage_planning.joint_operation.ranker_client import open_ranker
    from luggage_planning.joint_operation.ranker_selection import validate_selection
    if args.vectors:
        items = list(vector_windows(args.vectors))
    else:
        case = inspect_case(args.case)
        if args.out.resolve().is_relative_to(Path(case['source'])):
            raise ValueError('DERIVED_OUTPUT_INSIDE_SOURCE')
        items = [(ranking_window(row), row['dispatched']) for row in decision_records(case)]
    if not items:
        raise ValueError('NO_DECISION_WINDOWS')
    first = items[0][0]
    geometry = first.observation.geometry_hash
    mode = first.observation.search_mode
    if any(w.observation.geometry_hash != geometry or w.observation.search_mode != mode
           or w.request_id != first.request_id for w, _ in items):
        raise ValueError('INCONSISTENT_RANKING_SESSION')
    selection = validate_selection(args.position_ranker, args.policy_weights, mode, geometry)
    windows = []
    with open_ranker(selection, geometry) as client:
        for window, dispatch in items:
            infer = client is not None and bool(window.positions)
            ordered = client.rank_replay(window) if infer else window.native_order
            windows.append(dict(batch_index=window.batch_index, window_sha256=window.window_sha256,
                native_order=window.native_order, policy_order=ordered, original_dispatch=dispatch,
                decision=client.last_decision if infer else None))
        receipt = client.receipt if client else None
    return dict(schema='position-replay-v1', position_ranker=selection.position_ranker,
                request_id=first.request_id, selection=asdict(selection), receipt=receipt, windows=windows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    ingest = commands.add_parser('import', help='write a new case index referencing the original files')
    ingest.add_argument('--run', required=True, type=Path)
    ingest.add_argument('--out', required=True, type=Path)
    inspect = commands.add_parser('inspect', help='verify files and display the recorded stage results')
    inspect.add_argument('--case', required=True, type=Path)
    replay = commands.add_parser('rank', help='reorder the complete decision windows offline')
    source = replay.add_mutually_exclusive_group(required=True)
    source.add_argument('--case', type=Path)
    source.add_argument('--vectors', type=Path, help='held-out position-v1 vectors in reference order')
    replay.add_argument('--position-ranker', default='native', choices=('native', 'learned', 'hybrid'))
    replay.add_argument('--policy-weights', default='', help='absolute model.safetensors path')
    replay.add_argument('--out', required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == 'import':
            if args.out.resolve().is_relative_to(args.run.resolve()):
                raise ValueError('DERIVED_OUTPUT_INSIDE_SOURCE')
            report = import_case(args.run)
            write_result(args.out, 'case', report)
        elif args.command == 'inspect':
            report = inspect_case(args.case)
        else:
            report = rank(args)
            write_result(args.out, 'rank', report)
        print(json.dumps(report, sort_keys=True, allow_nan=False))
        return 0
    except (OSError, ValueError, EOFError, TypeError, RuntimeError, KeyError, IndexError, AttributeError) as error:
        print(json.dumps(dict(status='refused', error=str(error))), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
