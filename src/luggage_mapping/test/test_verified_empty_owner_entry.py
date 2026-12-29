"""Official owner entry controls use synthetic inputs, not deployment authority."""
from itertools import product
import json
import os
import subprocess

import yaml

from test_structure_owner_entry import inputs
from luggage_mapping.constraint_reuse import compare_motion_constraints
from luggage_mapping.entry_coverage import evaluate_entry_coverage
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.snapshot import same_native_collision_content
from luggage_mapping.verified_empty import VerifiedEmptyRegion


def _read_snapshot(config, rows, request_id):
    lease, page, surface, release = rows
    assert lease["identity"] == page["identity"] == surface["identity"]
    assert not lease["stale"] and release["status"] == "OK"
    cells = page["data"]["cells"]
    assert page["data"]["done"] and len(cells) == 1000
    assert all(c["index"] == [i % 10, i // 10 % 10, i // 100] for i, c in enumerate(cells))
    states = {"unknown": 0, "free": 1, "occupied": 2}
    sources = {"unknown": 0, "sensor": 1, "structure": 3, "verified_empty": 4}
    return assemble_snapshot(config, lease["identity"], 1, surface["data"],
        bytes(states[c["state"]] for c in cells), scene_revision="fixture-scene", request_id=request_id,
        evidence_sources=bytes(sources[c["evidence_source"]] for c in cells))


def test_partial_verification_through_real_owner_cli(inputs, tmp_path):
    geometry, config_file, structure, config = inputs
    config.update(scene_revision='fixture-scene',calibration_sha256='b'*64)
    config_file.write_text(yaml.safe_dump(config))
    projection=json.loads(structure.read_text())
    record=VerifiedEmptyRegion.from_record(dict(schema='verified_empty_region_v1',frame_id='container_link',length_unit='m',
        verification_id='synthetic-survey',container_instance_id='synthetic-only',
        geometry_hash=projection['geometry_hash'],structure_model_sha256=projection['model_sha256'],
        scene_revision='fixture-scene',calibration_sha256='b'*64,source_sha256='c'*64,
        verified_by='test-only',source_kind='survey',clock_domain='ros',acquired_stamp_ns=100,
        expires_stamp_ns=1000,begin_container=[-.405,-.405,.095],end_container=[.405,.405,.905],uncertainty_m=.011))
    commands=[dict(op='integrate',sensor_id='lidar',observation_id='ray',optical_frame='lidar',clock_domain='ros',
        geometry_hash=projection['geometry_hash'],epoch=1,stamp_ns=100,lidar_xyz=True,
        transform=dict(translation=[-.45,-.05,.45],rotation=[1,0,0,0,1,0,0,0,1],stamp_ns=100),points_m=[[.9,0,0]])]
    verify = dict(op='verify_empty', expected_epoch=1, now_ns=201, verification=record.record())
    release = dict(op='invalidate_verified_empty', expected_epoch=1, reason='physical_payload_released',
                   begin_container=[.02, .02, .52], end_container=[.18, .18, .68])
    captures = {}
    updates = [
        ('observed', None),
        ('verified', verify),
        ('released', release),
        ('replayed', dict(verify, now_ns=203)),
        ('revoked', dict(op='invalidate_verified_empty', expected_epoch=1, reason='disturbance')),
    ]
    for now, (name, update) in enumerate(updates, start=200):
        if update:
            commands.append(update)
        captures[name] = slice(len(commands), len(commands)+4)
        commands.extend([dict(op='acquire', now_ns=now),
                         dict(op='cells', begin=[0]*3, end=[10]*3), dict(op='surface'), dict(op='release')])

    request = tmp_path/'verification.yaml'
    request.write_text(yaml.safe_dump(commands))
    output = tmp_path/'result.yaml'
    result = subprocess.run([os.environ['OBSERVER_CORE_CLI'], '--geometry', str(geometry),
        '--config', str(config_file), '--commands', str(request), '--out', str(output)],
        capture_output=True, text=True, timeout=10)
    assert output.is_file(), result.stderr
    rows = yaml.load(output.read_text(), Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    assert result.returncode == 0, (result.stderr, [r for r in rows if r['status'] != r['expected_status']])
    adapter = ObserverConfiguration.load(geometry, config_file)
    maps = {name: _read_snapshot(adapter, rows[span], name) for name, span in captures.items()}
    observed, verified, released = maps['observed'], maps['verified'], maps['released']
    assert not observed.source.verified_empty_sha256
    assert verified.source.verified_empty_sha256 and released.source.verified_empty_sha256
    assert released.source.verified_empty_sha256 != verified.source.verified_empty_sha256
    assert observed.source.map_revision < verified.source.map_revision < released.source.map_revision
    assert maps['replayed'].source == released.source
    assert not maps['revoked'].source.verified_empty_sha256
    assert same_native_collision_content(observed, maps['revoked'])
    assert same_native_collision_content(released, maps['replayed'])

    before = observed.volume
    def index(x, y, z):
        return x+10*y+100*z

    rib, ray_end, ray_free = (index(x, 4, 4) for x in (4, 9, 5))
    assert (before.states[rib], before.evidence_sources[rib]) == (2, 3)
    assert (before.states[ray_end], before.evidence_sources[ray_end]) == (2, 1)
    assert (before.states[ray_free], before.evidence_sources[ray_free]) == (1, 1)
    eroded_interior = range(2, 8)
    added = {index(*p) for p in product(eroded_interior, repeat=3) if before.states[index(*p)] == 0}
    released_region = (5, 6)
    withdrawn = {index(*p) for p in product(released_region, repeat=3)}
    assert len(added) == 210 and withdrawn < added
    for name, expected in [('observed', set()), ('verified', added), ('released', added-withdrawn),
                           ('replayed', added-withdrawn), ('revoked', set())]:
        snapshot = maps[name]
        assert snapshot.source.observed_revision == 1 and snapshot.source.last_integrated_stamp_ns == 100
        counts = dict(evaluate_entry_coverage(snapshot).source_counts)
        assert counts['sensor'] == 9
        assert counts['verified_free'] == len(expected)
        for i, cell in enumerate(zip(snapshot.volume.states, snapshot.volume.evidence_sources)):
            original = (before.states[i], before.evidence_sources[i])
            assert cell == ((1, 4) if i in expected else original), (name, i)

    assert not same_native_collision_content(verified, released)
    comparison = compare_motion_constraints(verified, released, allow_free_discovery=True)
    assert not comparison.compatible and comparison.added_blocked == len(withdrawn)
    assert comparison.changed_cells == len(withdrawn)
