"""Real-process controls; a stdout cap must not cap diagnostic payload files."""
import hashlib
import subprocess
import sys

from bounded_process_log import BoundedProcessLog


def test_previous_host_file_limit_also_truncates_evidence(tmp_path):
    artifact=tmp_path/'limited-evidence.bin'
    process=subprocess.run(['/usr/bin/prlimit','--fsize=128','--',sys.executable,'-c',
        "from pathlib import Path;import sys;Path(sys.argv[1]).write_bytes(b'x'*4096)",str(artifact)],
        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=10)
    (tmp_path/'previous-policy.log').write_bytes(process.stdout)
    assert process.returncode!=0 and artifact.stat().st_size==128


def test_large_evidence_file_is_unaffected_by_small_stdout_budget(tmp_path):
    artifact=tmp_path/'artifact.bin';log=tmp_path/'driver.log'
    command=[sys.executable,'-c',
        "from pathlib import Path;import sys;Path(sys.argv[1]).write_bytes(b'x'*(9*1024**2));print('complete')",str(artifact)]
    with log.open('xb') as target:
        process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        output=BoundedProcessLog(process.stdout,target,128)
        assert process.wait(timeout=10)==0
        result=output.finish()
    assert artifact.stat().st_size==9*1024**2
    assert hashlib.sha256(artifact.read_bytes()).digest()==hashlib.sha256(b'x'*(9*1024**2)).digest()
    assert log.read_bytes()==b'complete\n' and not result['truncated'] and not result['error']


def test_overflow_is_explicit_bounded_and_does_not_block_child_exit(tmp_path):
    with (tmp_path/'driver.log').open('xb') as target:
        process=subprocess.Popen([sys.executable,'-c',"import sys;sys.stdout.buffer.write(b'z'*(1024**2))"],
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        output=BoundedProcessLog(process.stdout,target,4096)
        assert process.wait(timeout=10)==0
        result=output.finish()
    assert result['seen_bytes']==1024**2 and result['retained_bytes']==4096
    assert result['truncated'] and output.overflow.is_set() and not output.thread.is_alive()
    assert (tmp_path/'driver.log').stat().st_size==4096
