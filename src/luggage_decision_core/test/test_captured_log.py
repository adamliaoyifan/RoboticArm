"""A silent child redirect must not remain as an empty log."""
import subprocess
from pathlib import Path

from luggage_decision_tools.evidence import CapturedLog


def test_silent_child_removes_the_log(tmp_path):
    path = tmp_path / 'core.stderr.log'
    log = CapturedLog(path)
    subprocess.Popen(['/bin/true'], stdout=log, stderr=subprocess.STDOUT).wait()
    log.close()
    assert log.closed
    assert not path.exists()


def test_child_output_is_kept(tmp_path):
    path = tmp_path / 'core.stderr.log'
    log = CapturedLog(path)
    subprocess.Popen(['/bin/echo', 'ready'], stdout=log, stderr=subprocess.STDOUT).wait()
    log.close()
    assert path.read_text() == 'ready\n'


def test_drop_empty_log_leaves_text(tmp_path):
    from luggage_decision_tools.evidence import drop_empty_log
    empty = tmp_path / 'readiness.log'
    empty.write_bytes(b'')
    kept = tmp_path / 'launch.log'
    kept.write_text('connected\n')
    drop_empty_log(empty)
    drop_empty_log(kept)
    drop_empty_log(tmp_path / 'missing.log')
    assert not empty.exists()
    assert kept.read_text() == 'connected\n'
