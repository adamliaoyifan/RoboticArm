#!/usr/bin/env python3
"""Preflight the selected map consumer against its existing evidence judge.

This does not alter initialization or relax lidar_evidence.py. Startup-only
readiness has no map consumer and does not qualify a later product workload.
"""
import argparse
import hashlib
import json
from pathlib import Path

import yaml


def evaluate(profile, *, observation_sources=None, map_initialization, start):
    from luggage_description.runtime_profile import load_profile
    from luggage_sim_runtime.operation_launch import operation_o_sources
    if type(start) is not bool:
        raise ValueError('START_FLAG_MUST_BE_BOOLEAN')
    if map_initialization not in ('declared-empty', 'observed-only', 'verified-empty'):
        raise ValueError('INVALID_MAP_INITIALIZATION')
    path = Path(profile)
    if path.stat().st_size > 1024 * 1024:
        raise ValueError('PROFILE_SIZE_LIMIT')
    raw = path.read_bytes()
    try:
        document = yaml.safe_load(raw)
    except yaml.YAMLError as error:
        raise ValueError('INVALID_PROFILE_YAML') from error
    if not isinstance(document, dict) or not isinstance(document.get('runtime', {}), dict):
        raise ValueError('INVALID_PROFILE_RUNTIME')
    runtime = load_profile(path)
    if observation_sources is not None:
        runtime['operation_o_sources'] = observation_sources
    selected = operation_o_sources(runtime)
    compatible = not (selected in ('lidar', 'rgbd_lidar')
                      and map_initialization == 'declared-empty')
    refused = start and not compatible
    return dict(schema='capture-contract-v1', verdict='FAIL' if refused else 'PASS',
        reasons=['LIDAR_EVIDENCE_REQUIRES_OBSERVED_OR_VERIFIED_MAP'] if refused else [],
        selected_sources=selected, map_initialization=map_initialization,
        map_consumer_enabled=start, prospective_product_compatible=compatible,
        profile=str(path.resolve()), profile_sha256=hashlib.sha256(raw).hexdigest(),
        scope='Input compatibility only; no sensor, map, motion or capture-completeness qualification')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True,
                        help='JSON: profile, observation_sources?, map_initialization, start')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        options = json.loads(args.input.read_text())
        result = evaluate(**options)
    except (OSError, ValueError, TypeError) as error:
        result = dict(schema='capture-contract-v1', verdict='FAIL', reasons=[str(error)])
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps(result))
    return 0 if result['verdict'] == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
