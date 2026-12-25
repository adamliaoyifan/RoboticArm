#!/usr/bin/env python3
"""Check fixture settling from a recorded stream of world poses."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def decode_messages(raw):
    decoder = json.JSONDecoder()
    index = 0
    while index < len(raw):
        if raw[index].isspace():
            index += 1
            continue
        value, index = decoder.raw_decode(raw, index)
        yield value


def measure(spec, messages):
    initial = {b['name']: np.asarray(b['pose_world'][:3]) for b in spec['boxes']}
    maxima = {name: dict(samples=0, horizontal_m=0., vertical_m=0., angle_rad=0.) for name in initial}
    times = []
    for message in messages:
        stamp = message.get('header', {}).get('stamp', {})
        stamp_s = float(stamp.get('sec', 0)) + float(stamp.get('nsec', 0))*1e-9
        times.append(stamp_s)
        for pose in message.get('pose', []):
            name = pose.get('name', '')
            if name not in initial:
                continue
            p = pose['position']
            delta = np.array([p.get(k,0.) for k in ('x','y','z')])-initial[name]
            q = pose['orientation']
            rotation = Rotation.from_quat([q.get(k, 0.) for k in ('x','y','z')] + [q.get('w',1.)])
            baseline = next(b for b in spec['boxes'] if b['name'] == name)['pose_world'][3:]
            angle = (rotation * Rotation.from_euler('xyz', baseline).inv()).magnitude()
            m = maxima[name]
            m['samples'] += 1
            m['horizontal_m'] = max(m['horizontal_m'], float(np.linalg.norm(delta[:2])))
            m['vertical_m'] = max(m['vertical_m'], abs(float(delta[2])))
            m['angle_rad'] = max(m['angle_rad'], float(angle))
    end = max(times, default=0.)
    complete = end >= 4.9 and all(m['samples'] >= 20 for m in maxima.values())
    passed = complete and all(m['horizontal_m'] <= .003 and m['vertical_m'] <= .010
                              and m['angle_rad'] <= .01 for m in maxima.values())
    return dict(pass_=passed, capture_complete=complete, max_sim_stamp_s=end, models=maxima,
                thresholds=dict(horizontal_m=.003, vertical_m=.010, angle_rad=.01,
                                min_final_sim_stamp_s=4.9, min_samples_per_box=20))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture', type=Path, required=True, help='Generated fixture.json')
    parser.add_argument('--poses', type=Path, required=True, help='Recorded JSON pose messages')
    args = parser.parse_args()
    result = measure(json.loads(args.fixture.read_text()), decode_messages(args.poses.read_text()))
    print(json.dumps(result, allow_nan=False))
    return 0 if result['pass_'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
