"""Measure the same upright enumeration before comparing the extra manual work."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from recording import measure
from prescan_input import load
from luggage_planning.placement_prior import plane_study


def sample(label, run):
    assert Path(plane_study.__file__).is_relative_to(Path.cwd()/'install')
    snap, surface = load()
    with TemporaryDirectory() as temp:
        for case in ('P3-A', 'P3-B', 'P1-A', 'P1-B'):
            metrics = measure(snap, surface, Path(temp)/case, case, label == 'C')
            print(json.dumps(dict(side=label, run=run, **metrics)), flush=True)


if __name__ == '__main__':
    sample(sys.argv[1], int(sys.argv[2]))
