"""Read-only system boundaries. Historical captures are deliberately independent."""
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import yaml

from .pickup_samples import sha


def map_replay(root, archive, reference):
    from luggage_planning.deploy.manual_handoff import target_report

    target = yaml.safe_load((root/'deployment_ws/config/g10_preview.yaml').read_text())['target']
    rows = []
    for trial in reference['A']:
        for name, expected in trial['results'].items():
            file = archive/'E05'/f"full{trial['run']}"/(name+'.bin')
            if sha(file) != expected['sha256']:
                raise ValueError('different retained map')
            cells = np.fromfile(file, dtype='u1')
            dims = (149,197,159)
            if cells.size != np.prod(dims):
                raise ValueError('truncated grid')
            grid = SimpleNamespace(dimensions_xyz=dims, active=(cells!=3),
                                   evidence_sources=np.isin(cells,[1,2]).astype('u1').tobytes())
            report = target_report(grid, [target[:3], target[3:]])
            if report['missing_target_cells'] != 7 or report['active_target_cells'] != 4400:
                raise ValueError(report)
            rows.append(dict(run=trial['run'], source=name, digest=sha(file), optimistic_bound=report))
    if len(rows) != 4:
        raise ValueError('four retained map comparisons required')
    return rows


def detection_replay(reference):
    from luggage_msgs.srv import DetectLuggage
    from rclpy.serialization import deserialize_message
    from luggage_planning.deploy.manual_preview import PreviewPorts

    rows = []
    for item in reference['historical_detections']:
        path = Path(item['path'])
        if sha(path) != item['sha256']:
            raise ValueError('different retained detection')
        reply = deserialize_message(path.read_bytes(), DetectLuggage.Response)
        ports = SimpleNamespace(rpc=lambda *_: reply)
        files = {}
        try:
            PreviewPorts.measured_box(ports, SimpleNamespace(opened_ns=0), 0., files)
        except ValueError as exc:
            if str(exc) != 'PICKUP_DETECTION_FAILED: '+reply.message:
                raise
            rows.append(dict(path=str(path), sha256=sha(path), refused=str(exc)))
        else:
            raise ValueError('retained failed detection admitted')
    if len(rows) != 4:
        raise ValueError('incomplete detection archive')
    return rows


def obstacle_replay(archive, folder):
    from luggage_planning.deploy.manual_handoff import _snapshot
    from luggage_planning.placement_prior import volume

    digest = next(json.loads(line) for line in (archive/'E05/r1948-final.log').read_text().splitlines()
                  if line.startswith('{"prepared.cdr"'))
    files = {key: (folder/key).read_bytes() for key in digest}
    if not all(sha(folder/key) == value for key, value in digest.items()):
        raise ValueError('different R1948 archive')
    record = _snapshot(files)
    if record.source.map_revision != 1948:
        raise ValueError('different map revision')
    try:
        volume.blocked_volume_runs(record.volume,record.surface)
    except ValueError as exc:
        if 'private obstacle budget exceeded' not in str(exc):
            raise
        failure = str(exc)
    else:
        raise ValueError('expected recorded obstacle overflow')
    budget = volume.MAX_PRIVATE_OBSTACLE_BOXES
    with patch.object(volume, 'MAX_PRIVATE_OBSTACLE_BOXES', int(np.prod(record.volume.dimensions_xyz))):
        count = len(volume.blocked_volume_runs(record.volume,record.surface))
    if count != 35587 or budget != 20000 or volume.MAX_PRIVATE_OBSTACLE_BOXES != budget:
        raise ValueError((budget,count))
    return dict(diagnostic_obstacles=count, limit=budget, refused=failure, sha256=digest)


def integration(root, spec, captures, preview, limits, report):
    import sys
    from .pickup_replay import save
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('localhost-only environment required')
    sys.path.insert(0, str(root/'deployment_ws/src/luggage_orin_bringup/test'))
    from test_pickup_stack import two_boxes, rollback

    start = time.monotonic()
    archive = Path(os.environ['G10_PIN']).parents[2]/'g10-preview-g4'
    reference = json.loads((archive/'E06/retained-final.json').read_bytes())
    folder = Path(os.environ['G10_FIVE']).parent/'orin-g10-2012/4a25856c93'
    maps = map_replay(root,archive,reference)
    detections = detection_replay(reference)
    diagnostic = obstacle_replay(archive,folder)
    save(report.out/'retained.json',dict(maps=maps,detections=detections,r1948=diagnostic))
    report.timings.append(dict(archive_s=time.monotonic()-start))
    events = two_boxes(report.out)
    for row in events:
        report.frame(row)
        report.windows.writerow(('',row['label'],row['generation'],'','',row['domain'],
                                 json.dumps(row['verdict'])))
    profiles = rollback(report.out)
    save(report.out/'rollback.json',profiles)
    return dict(two_boxes=len(events[:2]), refused=len(events[2:]), rollback=len(profiles),
                archived_detections=len(detections), missing_target_cells=7,
                obstacle_boxes=diagnostic['diagnostic_obstacles'], execution_requests=0,
                motion_requests=0, vacuum_requests=0, hardware='not_evaluated')
