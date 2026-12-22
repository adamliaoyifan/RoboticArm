"""Replay Wave 0 R02 Box 4 against both phases of the same frozen observer lease."""
import json
import os
from pathlib import Path

import pytest

from luggage_decision_tools.input_geometry import observed_geometry
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.snapshot import MapSnapshot, MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface
from luggage_planning.joint_operation.admission_replay import digest, prepare_replay, read_object


def test_r02_box4_rejects_box2_only_before_pickup():
    wave = Path(os.environ.get('ELFIN_WAVE0_CORPUS',
        '/home/adamliao/work/elfin_humble_ws/docs/status/evidence/sim-mainline/'
        'p1_capacity_10r_w0.20261222_074948_8895ffa2'))
    if not wave.is_dir():
        pytest.skip('Wave 0 observer leases unavailable')
    prepare = wave/'R02/world/operation/prepare'
    key = 'e6cda91f204477c537633df73f9858c256e1545e24c3312058807f0835320104'
    archive = prepare/'admission'/key
    cpp = prepare/'cpp'/key
    record = read_object(archive, 'd37788686eb985c4e8c74efb1761e0b8cb83d1ff0ab996d201fc9a1be3c360a3')
    snapshot = read_object(archive, record['snapshot_sha256'])
    legacy, target = prepare_replay(record, snapshot)
    assert legacy.pose_verdict(target.translation, target.quaternion_xyzw)['accepted']

    # Bind a new in-memory replay to the same sensor data with the entry gate enabled.
    entry = dict(snapshot, bearing_policy='prepare')
    identity = digest(entry)
    branch = dict(record, snapshot_sha256=identity, inputs=dict(record['inputs'], snapshot_sha256=identity))
    gate, target = prepare_replay(branch, entry)
    assert gate.pose_verdict(target.translation, target.quaternion_xyzw)['reason'] == 'measured_direction_required'
    assert gate.support.digest == legacy.support.digest
    assert gate.support.thresholds == legacy.support.thresholds

    source = OperationMapSource(**snapshot['map_source'])
    confirmed = ConfirmedSurface(snapshot['confirmed_record_json'], b'', snapshot['confirmation_json'])
    evidence = snapshot['volume']
    volume = MapVolume(source, evidence['resolution'], (*evidence['origin_xy'], evidence['floor_z']),
                       tuple(evidence[k] for k in ('nx', 'ny', 'nz')), evidence['states'],
                       tuple(evidence['active']), evidence['evidence_sources'],
                       tuple(evidence['cargo_geometry_json']), elevation_evidence_digest=gate.support.digest)
    scene = Path(__file__).resolve().parents[2]/"luggage_description/config/scene_tf_deploy_update.yaml"
    args = load_scene_tf_config(str(scene)), MapSnapshot(source, confirmed, volume), (cpp/'scene.cdr').read_bytes()
    old = json.loads((cpp/'input.json').read_text())['geometry']
    settings = {k: old[k] for k in ('support_policy', 'support_thresholds', 'min_support_ratio')}
    execute, _ = observed_geometry(*args, **settings)
    assert execute['supports'] == old['supports']
    draft, _ = observed_geometry(*args, **settings, bearing_policy='prepare', support_model=gate.support)
    assert draft['blocked'] == execute['blocked']
    assert draft['supports'] == list(gate.support.patches)
    changed = [(a, b) for a, b in zip(execute['supports'], draft['supports'], strict=True) if a != b]
    assert changed and all(a['owner_id'].endswith('816e881a0d2e45ba86a5a9b5dfd98aadd590c92b892bd59f55505b40d02dcb5a')
                           and a == dict(b, measured_direction=a['measured_direction']) for a, b in changed)
    with pytest.raises(ValueError, match='SUPPORT_SNAPSHOT_MISMATCH'):
        observed_geometry(*args, **settings, bearing_policy='prepare', support_model=legacy.support)
