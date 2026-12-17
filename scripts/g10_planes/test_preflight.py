import hashlib
import pytest
from verify import reserve, verify_files


def test_preserve_old_outputs(tmp_path):
    sentinel = tmp_path/'old'
    sentinel.write_bytes(b'preserved')
    with pytest.raises(FileExistsError):
        reserve(tmp_path)
    assert sentinel.read_bytes() == b'preserved'


def test_verify_every_frame(tmp_path):
    checksum = tmp_path/'inputs'
    checksum.write_text(hashlib.sha256(b'xyz').hexdigest()+'  frame\n')
    with pytest.raises(FileNotFoundError):
        verify_files(tmp_path, checksum)
    frame = tmp_path/'frame'
    frame.write_bytes(b'bad')
    with pytest.raises(ValueError, match='checksum mismatch'):
        verify_files(tmp_path, checksum)
    frame.write_bytes(b'xyz')
    assert list(verify_files(tmp_path, checksum)) == ['frame']
