"""Frozen R1948 reader and 10 mm controlled observations for offline E2 tests."""
import csv
from dataclasses import asdict, replace
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from g10_planes.elevation.held_fixture import fixture_calibration
from g10_planes.integration.support.selection import empty_config
from g10_planes.integration.support.visual.export import CHECKPOINT, NATIVE_SHA256
from luggage_mapping.height_evidence import HeightEvidence, _layer
from luggage_mapping.height_rays import ErrorBudget, Hit
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot


def survey_snapshot(survey):
    """Rebind the archived native volume and its independent column export."""
    meta = json.loads((survey / 'source.json').read_bytes())
    base = Path(meta['path'])
    stored = json.loads((base / 'metadata.json').read_bytes())
    raw = (survey / 'native.bin').read_bytes()
    if (meta['checkpoint'] != CHECKPOINT or stored['checkpoint_sha256'] != CHECKPOINT
            or sha256(raw).hexdigest() != NATIVE_SHA256):
        raise ValueError('R1948_INPUT_CHANGED')
    config = ObserverConfiguration.load(base / 'geometry.yaml', base / 'observer.yaml')
    with (survey / 'columns.csv').open() as stream:
        columns = [dict(x=int(row['x']), y=int(row['y']), active_count=int(row['active']),
                        known_count=int(row['known']), has_occupied=bool(int(row['occupied'])),
                        top_z=float(row['top_z'])) for row in csv.DictReader(stream)]
    snapshot = assemble_snapshot(config, dict(stored['identity'], epoch=2), 1, columns, raw,
                                 scene_revision=CHECKPOINT[:32], request_id='offline-r1948')
    if asdict(snapshot.source) != meta['source']:
        raise ValueError('R1948_SOURCE_CHANGED')
    return snapshot


def control(name, noisy):
    truth = np.full((40, 55), .770)
    if name.startswith('step'):
        truth[20:] -= int(name[4:]) / 1000
    elif name == 'bump':
        truth[20, 27] += .030
    elif name == 'gap':
        truth[19:21] = np.nan
    elif name == 'pair':
        truth[:, 27] = np.nan
    elif name == 'slope':
        truth[:] = np.linspace(.750, .770, 55)
    elif name != 'flat':
        raise ValueError(name)
    views = np.repeat(truth[None], 3, axis=0)
    if noisy:
        views += np.random.default_rng(1948).choice([-.010, 0., .010], size=views.shape)
    # A point exactly on a face belongs to the occupied voxel below it.
    return truth, np.nextafter(views, -np.inf)


def control_snapshot(views):
    pitch = .01
    config = empty_config((.55, .40, .84), pitch=pitch)
    nx, ny, nz = config.dimensions_xyz
    states = np.zeros((nz, ny, nx), 'u1')
    for observation in views:
        y, x = np.nonzero(np.isfinite(observation))
        k = np.floor(observation[y, x] / pitch).astype(int)
        states[k, y, x] = 2
    counts = (states == 2).sum(axis=0)
    tops = nz - (states == 2)[::-1].argmax(axis=0)
    columns = [dict(x=x, y=y, active_count=nz, known_count=int(counts[y, x]),
                    has_occupied=bool(counts[y, x]), top_z=float(tops[y, x]*pitch))
               for y in range(ny) for x in range(nx)]
    identity = dict(epoch=2, map_revision=4, observed_revision=3, last_integrated_stamp_ns=3,
                    geometry_hash=config.descriptor()['geometry_hash'], config_digest=config.config_digest,
                    clock_domain='ros', initialization_id='entry-control',
                    declared_by='offline-fixture', initialization_stamp_ns=1)
    return assemble_snapshot(config, identity, 2, columns, states.tobytes(),
                             scene_revision='held-empty-s0', request_id='entry-control')


def control_heights(snapshot, views, *, paired, error_m, repeats=1):
    """Exercise the S1 frame/station reducer on one synthetic band per column.

    The separate native camera trial exercises complete S1 acquisition and band
    splitting. The control supplies only measurements and fixture associations.
    """
    v = snapshot.volume
    x0, y0, _ = v.origin_container
    stations = tuple((str(i), (i*.04, 0., 1.5)) for i in range(3))
    calibration = replace(fixture_calibration(), stations=stations,
                          errors=ErrorBudget(0., 0., 0., error_m, 0.))
    layers = []
    for y, x in zip(*np.nonzero(np.isfinite(views[0]))):
        x, y = int(x), int(y)
        instance = 'B' if paired and x > 27 else 'A'
        hits = tuple(Hit(calibration.sensor_id, f'view-{i}', x + 55*y, i+1, i+1, view, origin,
                         (x0 + (x+.5)*.01, y0 + (y+.5)*.01, float(views[i, y, x])),
                         'optical', instance, False, True)
                     for i, (view, origin) in enumerate(stations)) * repeats
        band = tuple(sorted(hits, key=lambda h: h.point_container[2]))
        layers.append(_layer(v, x, y, band, hits, calibration))
    return HeightEvidence(snapshot.source, calibration.digest, tuple(layers), ())
