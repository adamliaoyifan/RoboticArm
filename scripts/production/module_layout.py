"""Remove only explicitly relocated Python modules from a production install.

Colcon installs new module paths but leaves obsolete files behind. The checked-in
layout records the retired paths; it is migration metadata, never an import hook.
"""
import json
from pathlib import Path
import re


def load_layout(root):
    path = Path(root)/'src/luggage_planning/config/python_module_layout.json'
    record = json.loads(path.read_text())
    if record.get('schema_version') != 1 or not isinstance(record.get('modules'), dict):
        raise ValueError('invalid planning module layout')
    modules = record['modules']
    for old, new in modules.items():
        if (not re.fullmatch(r'(?:luggage_planning|luggage_gazebo)\.[a-z][a-z0-9_]*', old)
                or not re.fullmatch(r'luggage_planning\.[a-z][a-z0-9_]*\.[a-z][a-z0-9_]*', new)):
            raise ValueError('invalid relocated module name')
    # Multiple retired re-exports may share the same surviving implementation.
    return modules


def installed_package_directory(prefix, package="luggage_planning"):
    prefix = Path(prefix).resolve()
    candidates = []
    for local in ('', 'local/'):
        for kind in ('dist-packages', 'site-packages'):
            candidates.extend((prefix/package).glob(
                local+'lib/python*/'+kind+'/'+package))
    candidates = [p for p in candidates if p.is_dir()]
    if len(candidates) != 1 or not candidates[0].resolve().is_relative_to(prefix):
        raise ValueError('one concrete installed planning package required')
    return candidates[0]


def prune_relocated_modules(root, prefix):
    root = Path(root)
    modules = load_layout(root)
    obsolete = []
    # Validate the entire migration before deleting anything. An incomplete new
    # install or a reintroduced source module must leave the old install intact.
    for old, new in modules.items():
        old_relative = Path(*old.split('.')).with_suffix('.py')
        new_relative = Path(*new.split('.')).with_suffix('.py')
        old_package, new_package = old.split('.')[0], new.split('.')[0]
        installed = installed_package_directory(prefix, old_package)
        replacement = installed_package_directory(prefix, new_package).parent/new_relative
        if (root/'src'/old_package/old_relative).exists():
            raise ValueError('retired module exists in source: '+old)
        if not (root/'src'/new_package/new_relative).is_file() or not replacement.is_file():
            raise ValueError('relocated module missing from source/install: '+new)
        obsolete.append(installed/old_relative.name)
    record = json.loads((root/'src/luggage_planning/config/python_module_layout.json').read_text())
    for name in record.get('retired_modules', []):
        if not isinstance(name, str) or not re.fullmatch(r'luggage_planning(?:\.[a-z_][a-z0-9_]*){1,2}', name):
            raise ValueError('invalid retired module name')
        relative = Path(*name.split('.')[1:]).with_suffix('.py')
        if (root/'src/luggage_planning/luggage_planning'/relative).exists():
            raise ValueError('retired module exists in source: '+name)
        installed = installed_package_directory(prefix)
        target = installed/relative
        if not target.resolve().is_relative_to(installed.resolve()):
            raise ValueError('retired module escapes installed package')
        obsolete.append(target)
    removed = []
    for path in obsolete:
        if path.is_file() or path.is_symlink():
            path.unlink()
            removed.append(str(path))
        for cached in (path.parent/'__pycache__').glob(path.stem+'.*.pyc'):
            cached.unlink()
            removed.append(str(cached))
    return removed
