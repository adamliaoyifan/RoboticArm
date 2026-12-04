"""Real deployment/check CLI controls with synthetic bytes, never model facts."""
import json
from pathlib import Path
import subprocess
import sys
import semantic_assets


def fixture(prefix):
    for relative in semantic_assets.REQUIRED:
        path = semantic_assets.installed_share(prefix)/relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b'synthetic asset fixture')


def invoke(prefix, output, source=None):
    command = [sys.executable, str(Path(semantic_assets.__file__)),
               '--prefix', str(prefix), '--output', str(output)]
    if source is not None:
        command += ['--source-package', str(source)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=10)
    return result.returncode, json.loads(output.read_text())


def test_real_cli_detects_missing_empty_and_dangling_assets(tmp_path):
    prefix = tmp_path/'prefix'
    fixture(prefix)
    assert invoke(prefix, tmp_path/'healthy.json')[0] == 0
    victim = semantic_assets.installed_share(prefix)/semantic_assets.REQUIRED[0]
    victim.unlink()
    for label in ('missing', 'empty', 'dangling'):
        if label == 'empty':victim.touch()
        if label == 'dangling':
            victim.unlink()
            victim.symlink_to(tmp_path/'absent')
        code, result = invoke(prefix, tmp_path/(label+'.json'))
        assert code == 1 and result['verdict'] == 'FAIL'
        assert result['reasons'] == ['SEMANTIC_ASSET_MISSING_OR_EMPTY:'+semantic_assets.REQUIRED[0]]


def test_deployment_refuses_existing_destination_before_any_binding(tmp_path):
    import shutil
    origin = tmp_path/'origin'
    fixture(origin)
    source = tmp_path/'source'
    for destination, relative in semantic_assets.LINKS:
        path = semantic_assets.installed_share(origin)/destination
        target = source/relative
        target.parent.mkdir(parents=True, exist_ok=True)
        if path.is_dir():shutil.copytree(path,target)
        else:shutil.copyfile(path,target)
    prefix = tmp_path/'target'
    conflict = semantic_assets.installed_share(prefix)/'vendor/clip_pkg'
    conflict.mkdir(parents=True)
    code, result = invoke(prefix, tmp_path/'conflict.json', source)
    assert code == 1 and result['reasons'] == ['SEMANTIC_ASSET_TARGET_CONFLICT:'+str(conflict)]
    assert not (semantic_assets.installed_share(prefix)/'vendor/clip_models').exists()
    clean = tmp_path/'clean'
    assert invoke(clean,tmp_path/'deployed.json',source)[0] == 0
    assert invoke(clean,tmp_path/'repeat.json',source)[0] == 0
