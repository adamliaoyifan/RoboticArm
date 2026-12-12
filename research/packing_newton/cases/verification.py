"""Offline archive checks shared by the export verifier and timed re-reads."""
import json
from pathlib import Path
import shutil
import tempfile
import time

from .archive import canonical, digest


def require_recording_identity(case_id, hashes):
    """Reserve live coverage IDs for the original MCAPs, independent of profile paths."""
    if case_id not in ('R5', 'R6'):
        return
    manifest = json.loads(Path(__file__).with_name('recordings.json').read_bytes())
    expected = next(row['sha256']['recording'] for row in manifest['cases'] if row['case_id'] == case_id)
    if hashes.get('recording') != expected:
        raise ValueError('CASE_RECORDING_MISMATCH')


def summary(case):
    header = case.metadata
    checksums = case.checksums()
    return dict(case_id=header['case_id'], session=header['session'], epoch=header['epoch'],
                revision=header['revision'], tick=header['tick'], clock_domain=header['clock_domain'],
                source=header['source'], scene_sha256=header['scene_sha256'],
                checksums=checksums, digest=digest(canonical(checksums)),
                stage='decision_replay' if header['admission_sha256'] else 'map_diagnostics',
                admission_sha256=header['admission_sha256'], missing=header['missing'],
                prepare='not_evaluated', physical_reconstruction='not_evaluated')


def timed_roundtrips(out, snapshot, export, restore):
    """Exclude the first observation and warmup from the twenty measured round trips."""
    samples = []
    for index in range(22):
        with tempfile.TemporaryDirectory(dir=out) as directory:
            path = Path(directory) / 'case'
            started = time.perf_counter()
            try:
                export(path)
                if restore(path) != snapshot:
                    raise ValueError('CASE_ROUNDTRIP_MISMATCH')
                samples.append(time.perf_counter() - started)
            except Exception:
                shutil.copytree(directory, out / f'failed_roundtrip_{index}')
                raise
    measured = samples[2:]
    return dict(first_s=samples[0], warmup_s=samples[1], events_s=measured,
                p95_s=sorted(measured)[18], limit_s=2.0)


def check_reread(path, original, reread):
    changed = [k for k, value in original.items() if value != reread.get(k)]
    return dict(changed_fields=changed, manifest_bytes=(path / 'manifest.json').stat().st_size,
                map_bytes=(path / 'map.npz').stat().st_size, **original)
