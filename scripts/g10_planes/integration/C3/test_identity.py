from dataclasses import asdict, replace
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from time import monotonic_ns
import traceback

import pytest

from luggage_mapping.placement_surface import derive_placement_surface
from luggage_planning.placement_prior.plane_study import select_plane, study_plane
from scripts.g10_planes.f03b.snapshot import restore
from scripts.g10_planes.f06a.counterfactual import revise


def replay_digests(run):
    paths = [*sorted((run / 'input').iterdir()), run / 'candidate/native.bin',
             run / 'candidate/columns.csv', run / 'candidate/P3-A-rank.json']
    return {str(path.relative_to(run)): sha256(path.read_bytes()).hexdigest()
            for path in paths if path.is_file()}


def map_identity(snapshot):
    volume = snapshot.volume
    return dict(source=asdict(snapshot.source), surface=snapshot.surface.identity,
                origin=volume.origin_container, resolution=volume.resolution_m,
                dimensions=volume.dimensions_xyz, states=sha256(volume.states).hexdigest())


def reject_checkpoint(executable, inputs, record):
    path = inputs / 'map.checkpoint'
    original = path.read_bytes()
    tampered = original.replace(b'map_revision: 1948', b'map_revision: 1949', 1)
    assert b'map_revision: 1948' in original[:512]
    path.write_bytes(tampered)
    record.update(checkpoint_sha256=sha256(tampered).hexdigest(), stage='read_checkpoint')
    attempt = Path('attempt')
    attempt.mkdir()
    with (attempt / 'stdout').open('w') as stdout, (attempt / 'stderr').open('w') as stderr:
        result = subprocess.run(['prlimit', '--core=0:0', '--', executable, inputs],
                                cwd=attempt, stdout=stdout, stderr=stderr, timeout=120)
    record.update(exit_code=result.returncode, stderr=(attempt / 'stderr').read_text())
    assert result.returncode != 0
    assert record['expected'] in record['stderr']
    record['reason'] = record['expected']
    assert not (attempt / 'stdout').read_bytes()
    assert not (attempt / 'native.bin').exists()
    assert not (attempt / 'columns.csv').exists()


def reject_selection(snapshot, surface, inputs, rank, record):
    selection = select_plane(surface, 3)
    assert asdict(selection) == rank['selection']
    dims, padding = rank['dimensions'], rank['padding']
    record.update(selection=asdict(selection), dimensions=dims, padding=padding)
    volume = snapshot.volume
    if record['case'] == 'origin':
        x, y, z = volume.origin_container
        shifted = replace(volume, origin_container=(x + volume.resolution_m, y, z))
        changed = replace(snapshot, volume=shifted)
    elif record['case'] == 'resolution':
        changed = replace(snapshot, volume=replace(volume, resolution_m=2 * volume.resolution_m))
    else:
        record['stage'] = 'original_selection'
        original = study_plane(snapshot, selection, dims, padding_m=padding)
        record['original_windows'] = [p.window.key for p in original.ranked]
        assert len(original.ranked) == 6
        record['stage'] = 'paired26'
        changed = revise(snapshot, inputs, 'paired26')
        assert changed.source.content_sha256 != snapshot.source.content_sha256
        fresh = derive_placement_surface(changed, expected_source=changed.source)
        record['fresh_selection'] = asdict(select_plane(fresh, selection.plane_id))
    record.update(stage='study_plane', attempted_map=map_identity(changed))
    with pytest.raises(ValueError) as rejected:
        study_plane(changed, selection, dims, padding_m=padding)
    record['reason'] = str(rejected.value)
    assert record['reason'] == record['expected']


@pytest.mark.parametrize('case,expected', [
    ('checkpoint', 'CHECKPOINT_CHECKSUM_MISMATCH'),
    ('origin', 'PLACEMENT_SURFACE_INVALID_GEOMETRY_OR_IDENTITY'),
    ('resolution', 'G10 study requires 10 mm cells'),
    ('map_switch', 'PLACEMENT_SURFACE_SNAPSHOT_REQUIRED'),
])
def test_reject_old_identity(case, expected, monkeypatch):
    run = Path(os.environ['R1948_RUN']).resolve()
    root = run / 'identity'
    root.mkdir(exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=case + '-', dir=root))
    monkeypatch.chdir(work)
    monkeypatch.delenv('R1948_RESTORE_TIMING', raising=False)
    record = dict(case=case, expected=expected, stage='prepare', start_ns=monotonic_ns(),
                  clock='monotonic_ns', run=str(run),
                  revision=(run / 'revision').read_text().strip(),
                  dirty_count=len((run / 'git-status.txt').read_text().splitlines()))
    try:
        assert (run / 'exit').read_text().strip() == '0'
        record['before'] = replay_digests(run)
        inputs = shutil.copytree(run / 'input', work / 'input', copy_function=shutil.copyfile)
        record['stage'] = 'restore'
        snapshot, surface = restore(inputs, run / 'restore')
        record['current'] = map_identity(snapshot)
        record['request_ns'] = monotonic_ns()
        try:
            if case == 'checkpoint':
                reject_checkpoint(run / 'restore', inputs, record)
            else:
                rank = json.loads((run / 'candidate/P3-A-rank.json').read_text())
                reject_selection(snapshot, surface, inputs, rank, record)
        finally:
            record['current_after'] = map_identity(snapshot)
            record['after'] = replay_digests(run)
        record['stage'] = 'check_unchanged'
        assert record['current'] == record['current_after']
        assert record['before'] == record['after']
        record['result'] = 'pass'
    except BaseException:
        record.update(result='fail', failure=traceback.format_exc())
        raise
    finally:
        record.update(end_ns=monotonic_ns(), artifacts={
            str(p.relative_to(work)): p.stat().st_size for p in work.rglob('*') if p.is_file()})
        record['replay_possible'] = ('input/map.checkpoint' in record['artifacts']
                                     and (run / 'restore').is_file())
        record['capture_complete'] = 'current_after' in record and 'reason' in record
        (work / 'manifest.json').write_text(json.dumps(record, indent=2) + '\n')
