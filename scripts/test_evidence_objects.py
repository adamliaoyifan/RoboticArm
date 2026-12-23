from concurrent.futures import ThreadPoolExecutor
import os
import pytest
from evidence_objects import Refusal, pack, restore, regular_path


def test_roundtrip_shared_bytes_and_independent_outputs(tmp_path):
    store = tmp_path/'cold'
    for name in ('a','b'):
        (tmp_path/name).write_bytes(b'evidence'*8192)
    (tmp_path/'a').chmod(0o440)
    with ThreadPoolExecutor(2) as pool:
        rows = list(pool.map(lambda name: pack(tmp_path, name, store), ('a','b')))
    assert len(list(store.iterdir())) == 1
    for row in rows:
        src = tmp_path/row['source']['path']
        target = src.with_suffix('.restored')
        restore(row, store, target)
        assert src.read_bytes() == target.read_bytes()
        assert src.stat().st_mode == target.stat().st_mode
        assert src.stat().st_mtime_ns == target.stat().st_mtime_ns
        with pytest.raises(Refusal):
            restore(row, store, target)
    (tmp_path/'b.restored').write_bytes(b'different')
    assert (tmp_path/'a.restored').read_bytes() == (tmp_path/'a').read_bytes()


def test_bad_object_or_space_does_not_publish(tmp_path):
    store = tmp_path/'objects'
    (tmp_path/'a').write_bytes(b'original')
    row = pack(tmp_path,'a',store)
    with pytest.raises(Refusal):
        restore(row,store,tmp_path/'new',reserve=2**61)
    blob, = store.iterdir()
    blob.write_bytes(b'bad')
    with pytest.raises(Refusal):
        restore(row,store,tmp_path/'new')
    assert not (tmp_path/'new').exists()


def test_path_boundary(tmp_path):
    os.symlink(tmp_path,tmp_path/'dir')
    for name in ('/absolute','../parent','dir/file'):
        with pytest.raises(Refusal):
            regular_path(tmp_path,name)


def test_restore_prefix_matches_directories_and_preflights_collisions(tmp_path):
    from evidence_objects import main

    src = tmp_path / 'src'
    dst = tmp_path / 'restore'
    common = ['--ledger', str(tmp_path / 'ledger'), '--store', str(tmp_path / 'objects')]
    paths = ['run/first', 'run/sub/second', 'run-extra/file']
    for name in paths:
        (src / name).parent.mkdir(parents=True, exist_ok=True)
        (src / name).write_bytes(b'same data')
    main(['pack', '--root', str(src), *common, *paths])
    assert len(list((tmp_path / 'objects').iterdir())) == 1
    args = ['restore', '--root', str(dst), *common, '--prefix', 'run']
    main(args)
    assert (dst / paths[1]).read_bytes() == b'same data'
    assert not (dst / paths[2]).exists()
    (dst / paths[0]).unlink()
    with pytest.raises(Refusal):
        main(args)
    assert not (dst / paths[0]).exists()
    with pytest.raises(Refusal):
        main([*args[:-1], 'absent'])
