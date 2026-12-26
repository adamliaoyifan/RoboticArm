"""S1 controlled replay. The observer only receives dated camera returns.

C fits a single synthetic sensor bias. V holds out layouts and viewing direction.
No real mount, IMU, PTP or material qualification is inferred from this run.
"""
import argparse
from dataclasses import asdict, replace
from hashlib import sha256
import json
from pathlib import Path
import statistics
import time

import numpy as np
from luggage_msgs.msg import SurfaceContractV2
from rclpy.serialization import deserialize_message

from luggage_mapping.surface import freeze
from g10_planes.elevation.held_fixture import (
    INNER, camera_frame, empty_map, fixture_calibration, integrate, measure,
)


INPUT_SHA256 = 'c8cbdc3cc713b12ebde93aff08e38313f25e5680fbd6bbb724bfea1d01903dbd'
PHASES = ('plate', 'step', 'removed')
# Distance between cameras is 80 mm. Each capture is static at its own pose.
PERIOD_NS = {'slow': 1_000_000_000, 'fast': 250_000_000}


def checked_initial(inputs):
    raw = inputs.read_bytes()
    if sha256(raw).hexdigest() != INPUT_SHA256:
        raise ValueError('FROZEN_S0_INPUT_CHANGED')
    origin = json.loads(raw)
    initial = empty_map(INNER)
    if (asdict(initial.source) != origin['frozen']['source']
            or initial.surface.identity != origin['frozen']['surface']):
        raise ValueError('INITIAL_MAP_MISMATCH')
    native = inputs.parent/'controls/native'
    for name, actual in [('states.bin', initial.volume.states),
                         ('active.bin', bytes(initial.volume.active)),
                         ('surface.cdr', initial.surface.surface_cdr)]:
        path = native/name
        blob = path.read_bytes()
        if sha256(blob).hexdigest() != origin['digests'][str(path)]:
            raise ValueError('S0_ARCHIVE_CHANGED')
        # CDR padding may differ between allocations. Compare every decoded field.
        if name == 'surface.cdr':
            blob, actual = (deserialize_message(b, SurfaceContractV2) for b in (blob, actual))
        if blob != actual:
            raise ValueError(f'INITIAL_RECORD_MISMATCH {name}')
    return initial


def render(initial, session, speed, bias_m):
    holdout = session.startswith('V')
    shift = int(session[-1])-2
    x, y = .02*shift, .02*shift if holdout else 0.
    plate = (x-.14, y-.10, x+.14, y+.10, .25+.02*shift)
    step = (plate[0] if holdout else x, y if holdout else plate[1],
            plate[2], plate[3], plate[4]+.025)
    calibration = replace(fixture_calibration(x, y, reverse=holdout), bias_m=bias_m)
    windows = []
    stamp = 0
    for phase in PHASES:
        frames = []
        surfaces = [plate, step] if phase == 'step' else [plate]
        # More free rays after removal let native log-odds clear the earlier
        # occupied step. No map reset or consumer-side clearing.
        for i in range(9 if phase == 'removed' else 3):
            origin = calibration.stations[(stamp // PERIOD_NS[speed]) % 2][1]
            stamp += PERIOD_NS[speed]
            # A fixed +1 mm optical bias and a zero-centred three-frame cycle.
            noise_mm = 1 + (i+shift) % 3 - 1
            frames.append(camera_frame(initial.source, origin, stamp, surfaces, noise_mm=noise_mm))
        windows.append(frames)
    return calibration, windows, dict(plate=plate, step=step)


def score(snapshot, proposal, phase, truth):
    """Use the entire predetermined ROI. Score precision away from the 20 mm edges."""
    pitch = snapshot.volume.resolution_m
    nx, ny, _ = snapshot.volume.dimensions_xyz
    ox, oy, _ = snapshot.volume.origin_container
    x0, y0, x1, y1, z = truth['plate']
    sx, sy, _, _, top = truth['step']
    cells = {(l.x, l.y): l for l in proposal.layers if l.qualified}
    measured = {(l.x, l.y) for l in proposal.layers}
    errors, halfwidth, covered = [], [], []
    expected = hits = accepted = interior = upper = upper_expected = conflicts = 0
    conflicted = {(l.x, l.y) for l in proposal.layers if l.latest_conflict}
    for ix in range(nx):
        x = ox+(ix+.5)*pitch
        for iy in range(ny):
            y = oy+(iy+.5)*pitch
            if not (x0 <= x < x1 and y0 <= y < y1):
                continue
            key = (ix, iy)
            expected += 1
            hits += key in measured
            accepted += key in cells
            conflicts += key in conflicted
            if min(x-x0, y-y0, x1-x, y1-y) < .02:
                continue
            if phase == 'step' and min(abs(x-sx), abs(y-sy)) < .02:
                continue
            raised = phase == 'step' and x >= sx and y >= sy
            interior += 1
            upper_expected += raised
            if key not in cells:
                continue
            layer = cells[key]
            target = top if raised else z
            upper += raised
            errors.append((layer.z_container-target)*1000)
            halfwidth.append((layer.high_z_container-layer.low_z_container)*500)
            covered.append(bool(layer.low_z_container <= target <= layer.high_z_container))
    if not errors:
        raise ValueError('NO_INTERIOR_HITS')
    return dict(reference_cells=expected, raw_hit_cells=hits, qualified_cells=accepted,
                missing=expected-hits, conflicts=conflicts, interior=interior,
                positions=len(errors), step_positions=upper, step_reference=upper_expected,
                median_mm=statistics.median(errors), p95_mm=float(np.percentile(np.abs(errors), 95)),
                coverage=statistics.mean(covered), halfwidth_mm=statistics.median(halfwidth))


def run_session(out, binary, initial, session, speed, bias_m, repeats):
    directory = out/f'{session}-{speed}'
    calibration, windows, truth = render(initial, session, speed, bias_m)
    (out/f'{directory.name}-truth.json').write_bytes(freeze(truth))
    (out/f'{directory.name}-calibration.json').write_bytes(freeze(asdict(calibration)))
    previous = None
    rows = []
    for i, (snapshot, inputs) in enumerate(integrate(directory, binary, initial, windows)):
        phase = PHASES[i]
        path = directory/str(i)
        proposal, times = measure(snapshot, inputs, calibration, repetitions=1+repeats)
        (path/'evidence.json').write_bytes(freeze(asdict(proposal)))
        scorecard = score(snapshot, proposal, phase, truth)
        changed = snapshot.source.content_sha256 != inputs['start'].content_sha256
        invalidated = previous is None or not previous.current(snapshot, calibration.digest)
        passed = (changed and invalidated and scorecard['positions'] >= 30
                  and scorecard['missing'] == 0 and scorecard['positions'] == scorecard['interior']
                  and (phase != 'step' or scorecard['step_positions'] >= 30)
                  and max(times) <= 10.)
        row = dict(session=session, speed=speed, phase=phase, passed=passed,
                   period_ns=PERIOD_NS[speed], synthetic_speed_m_s=.08e9/PERIOD_NS[speed],
                   observed_revision=snapshot.source.observed_revision,
                   map_revision=snapshot.source.map_revision,
                   old_evidence_invalidated=invalidated, content_changed=changed,
                   source=snapshot.source.content_sha256, warmup_s=times[0], elapsed_s=times[1:],
                   frames=len(inputs['frames']), faces=len(proposal.faces), **scorecard)
        (path/'score.json').write_bytes(freeze(row))
        print(directory.name, phase, scorecard['positions'], scorecard['conflicts'], passed, flush=True)
        rows.append(row)
        previous = proposal
    return rows


def summarize(rows):
    groups = {}
    for speed in PERIOD_NS:
        for phase in PHASES:
            samples = [r for r in rows if r['session'].startswith('V')
                       and r['speed'] == speed and r['phase'] == phase]
            if len(samples) < 3 or any(r['positions'] < 30 for r in samples):
                groups[f'{speed}-{phase}'] = dict(status='not_evaluated')
                continue
            metrics = {k: statistics.mean(abs(r[k]) for r in samples)
                       for k in ('median_mm', 'p95_mm', 'coverage', 'halfwidth_mm')}
            passed = (metrics['median_mm'] <= 5. and metrics['p95_mm'] <= 10.
                      and metrics['coverage'] >= .90 and metrics['halfwidth_mm'] <= 10.)
            groups[f'{speed}-{phase}'] = dict(status='pass' if passed else 'fail', **metrics)
    return groups


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('inputs', type=Path)
    p.add_argument('binary', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('--smoke', action='store_true')
    args = p.parse_args()
    out = args.out
    out.mkdir()
    started = time.monotonic()
    initial = checked_initial(args.inputs.resolve())
    rows = []
    bias = 0.
    for batch in ('C', 'V'):
        if batch == 'V':
            bias = statistics.median(r['median_mm'] for r in rows)/1000
            (out/'fit.json').write_bytes(freeze(dict(synthetic_bias_m=bias, training_windows=len(rows))))
        for session in range(1, 2 if args.smoke else 4):
            for speed in PERIOD_NS:
                rows.extend(run_session(out, args.binary, initial, f'{batch}0{session}',
                                        speed, bias, 1 if args.smoke else 5))
    groups = summarize(rows)
    timing = [t for r in rows for t in r['elapsed_s']]
    passed = all(r['passed'] for r in rows) and (
        args.smoke or all(g['status'] == 'pass' for g in groups.values()))
    summary = dict(mode='rehearsal' if args.smoke else 'controlled', synthetic_only=True,
                   outcome='pass' if passed else 'fail', s0_inputs_sha256=INPUT_SHA256,
                   field='not_evaluated', baseline='not_comparable_new_interface',
                   fitted_bias_m=bias, elapsed_s=time.monotonic()-started,
                   time_s=dict(count=len(timing), minimum=min(timing),
                               median=statistics.median(timing), maximum=max(timing)),
                   groups=groups, windows=len(rows), rows=rows)
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    if not passed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
