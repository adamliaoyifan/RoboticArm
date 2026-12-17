"""Explore both archived dimensions up to the missing fresh suction evidence."""
from dataclasses import asdict
import json
from pathlib import Path
import sys

import yaml
from luggage_msgs.msg import DetectionFrame
from rclpy.serialization import deserialize_message
from luggage_planning.placement_prior.plane_study import select_plane, study_plane
from snapshot import restore


def run(root, attachment):
    current, surface = restore(root/'input', str(root/'restore'))
    padding = yaml.safe_load(attachment.read_text())['planar_padding_m']
    for case in 'AB':
        frame = deserialize_message((root/'input'/case).read_bytes(), DetectionFrame)
        size = frame.box.width, frame.box.depth, frame.box.height
        for plane in (3, 1):
            selection = select_plane(surface, plane)
            study = study_plane(current, selection, size, padding_m=padding)
            record = dict(frame=case, selection=asdict(selection), dimensions=size,
                          shortlist=[asdict(p) for p in study.shortlist], ranked=len(study.ranked),
                          solve='not_evaluated', reason='NO_FRESH_RETAINED_SUCTION_OBSERVATION')
            Path(f'{case}-P{plane}.json').write_text(json.dumps(record, default=lambda v: v.item()))


if __name__ == '__main__':
    run(Path.cwd(), Path(sys.argv[1]))
