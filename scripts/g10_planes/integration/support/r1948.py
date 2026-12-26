"""Optional S0 geometry survey. Inputs are the original ULD checkpoint and CASES.csv.

Build the reader with scripts/g10_planes/r1948_common.bash build_r1948_restore.
No pickup observations, inferred free cells, motion or owner writes are used.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict
import gzip
from hashlib import sha256
import json
import os
from pathlib import Path
import time

from g10_planes.f03b.snapshot import restore
from g10_planes.integration.support.selection import select
from g10_planes.integration.support.workload import CASES_SHA256, DIRECTIONS, AUTO


CHECKPOINT_SHA256 = '9ab8035ab74c6271e593d4842b56645c04dd5744cf943d809d7991a7711bad69'


def _save_grid(path, rows):
    """Preserve per-window support and first refusal in request order."""
    with gzip.open(path, 'wt', compresslevel=2) as stream:
        writer = csv.writer(stream)
        writer.writerow(('candidate_id', 'yaw_rad', 'x_m', 'y_m', 'z_m', 'support_ratio',
                         'unknown_columns', 'penetration_columns', 'volume_verified', 'first_reason'))
        for row in rows:
            support = row['detail']['support']
            writer.writerow((row['candidate_id'], row['heading_theta'], *row['center_container'],
                             support.get('support_ratio'), support.get('unknown_columns'),
                             support.get('penetration_columns'), row['volume_verified'], row['reason']))


def _case(snapshot, case):
    wdh = tuple(int(case[key]) / 1000 for key in ('width_mm', 'depth_mm', 'height_mm'))
    folder = Path(case['id'])
    folder.mkdir()
    with (folder / 'requests.jsonl').open('x') as stream:
        for pose, yaw in (*DIRECTIONS, AUTO):
            grid = folder / f'{pose}-{yaw}.csv.gz'
            info = {}
            start = time.monotonic_ns()
            targets = select(snapshot, wdh, pose_id=pose, yaw_deg=yaw, diagnostics=info,
                             on_candidates=lambda rows: _save_grid(grid, rows))
            row = dict(case_id=case['id'], wdh=wdh, pose_id=pose, yaw_deg=yaw, grid=str(grid),
                       source=snapshot.source.content_sha256, targets=[asdict(t) for t in targets],
                       diagnostics=info, elapsed_with_evidence_ns=time.monotonic_ns() - start,
                       motion='not_evaluated', feedback='not_evaluated')
            stream.write(json.dumps(row, allow_nan=False) + '\n')
            stream.flush()
    return case['id']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path)
    parser.add_argument('reader', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--source', type=Path,
                        default=Path.home() / 'robotarm_bags/g10-prescan-20261215-1759')
    parser.add_argument('--workers', type=int, default=1)
    args = parser.parse_args()
    source, reader = args.source.resolve(), args.reader.resolve()
    if (sha256(args.cases.read_bytes()).hexdigest() != CASES_SHA256
            or sha256((source / 'map.checkpoint').read_bytes()).hexdigest() != CHECKPOINT_SHA256):
        raise ValueError('S0_SURVEY_INPUT_MISMATCH')
    with args.cases.open() as stream:
        cases = list(csv.DictReader(stream))
    # The D2 restore reader writes native.bin and columns.csv in its cwd.
    args.output.mkdir()
    os.chdir(args.output)
    snapshot, _ = restore(source, reader)
    if snapshot.source.map_revision != 1948:
        raise ValueError('R1948_REQUIRED')
    Path('source.json').write_text(json.dumps(dict(
        source=asdict(snapshot.source), path=str(source), checkpoint=CHECKPOINT_SHA256,
        cases=CASES_SHA256, reader=sha256(reader.read_bytes()).hexdigest(),
        workers=args.workers, scope='geometry_only'), indent=2) + '\n')
    with ProcessPoolExecutor(max_workers=args.workers) as workers:
        for completed in workers.map(_case, [snapshot] * len(cases), cases):
            print(completed, flush=True)


if __name__ == '__main__':
    main()
