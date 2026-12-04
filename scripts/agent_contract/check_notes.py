#!/usr/bin/env python3
"""Role-note validator used by the global contract gate and its scoped CLI.

Historical imports explain unknown facts; they waive no required field/section.
Only the frozen 2026-11-17 baseline may supply imported role-note identities.
The registry is reviewed data, not a source of task/dependency pass verdicts.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re

REGISTRY = Path('scripts/agent_contract/registry/agent_contract_repair_20261117/imports.json')
IMPORT_ID = 'agent-contract-20261117'


def metadata(text):
    return dict(re.findall(r'^- ([a-z_]+): (.*)$', text.split('\n## ', 1)[0], re.M))


def iso_timestamp(value):
    try:
        return datetime.fromisoformat(value).utcoffset() is not None
    except (ValueError, TypeError):
        return False


def validate_note(root, path):
    relative = path.relative_to(root).as_posix()
    text = path.read_text(encoding='utf-8')
    meta = metadata(text)
    errors = []
    role = path.parent.name
    if not re.fullmatch(r'docs/agents/(reviews|eng|test)/\d{4}-\d{2}-\d{2}_\d{4}_.+\.md', relative):
        errors.append('does not match note filename convention')
    required = ['agent', 'model', 'cli']
    if meta.get('role') != role:
        errors.append(f"is missing '- role: {role}'")
    if meta.get('status') not in {'done', 'open'}:
        errors.append("is missing '- status: done|open'")
    sections = ['Summary', 'Pointers']
    if meta.get('parent'):
        required.append('subtask')
        if role == 'eng':
            required.extend(['base_revision', 'started_at', 'completed_at'])
            sections.extend(['Requirement', 'Result'])
        if role == 'test':
            required.append('revision')
    for field in required:
        if not meta.get(field):
            errors.append(f"is missing '- {field}: ...'")
    for section in sections:
        if not re.search(r'^## ' + section + r'$', text, re.M):
            errors.append(f"is missing '## {section}'")

    # Existing README permits model: unknown even on old non-imported notes.
    # Unknown lifecycle/revision data require the restricted import provenance.
    imported = meta.get('historical_import')
    if not imported:
        registry_path = root / REGISTRY
        if registry_path.exists():
            try:
                if relative in json.loads(registry_path.read_text())['notes']:
                    errors.append('registered historical note is missing import marker')
            except (ValueError, KeyError, TypeError) as error:
                errors.append(f'invalid historical registry: {error}')
        if any(meta.get(k) == 'unknown' for k in ['agent', 'cli', 'base_revision', 'started_at', 'completed_at', 'historical_status', 'historical_note_time']):
            errors.append('unknown historical field requires registered import')
        return errors
    if imported != IMPORT_ID:
        errors.append('unregistered historical import ID')
        return errors
    try:
        registry = json.loads((root / REGISTRY).read_text())
        if registry.get('schema') != 'agent-historical-imports-v1' or registry.get('id') != IMPORT_ID:
            raise ValueError('invalid historical registry schema')
        record = registry['notes'].get(relative)
        if record is None:
            raise ValueError('unregistered historical import note')
        baseline = json.loads((root / REGISTRY.parent / registry['baseline']).read_text())
        findings = json.loads((root / REGISTRY.parent / registry['findings']).read_text())
        original = record['original_path']
        if original not in {f['file'] for f in findings['findings']}:
            raise ValueError('historical source is outside frozen findings')
        if not original.startswith(f'docs/agents/{role}/') or '..' in Path(original).parts:
            raise ValueError('historical source is not a same-role note')
        original_hashes = {r['path']: r['sha256'] for r in baseline['originals']}
        data = (root / REGISTRY.parent / 'originals' / original).read_bytes()
        actual_hash = hashlib.sha256(data).hexdigest()
        if record['original_sha256'] != actual_hash or original_hashes.get(original) != actual_hash:
            raise ValueError('historical original digest mismatch')
        if not iso_timestamp(meta.get('migrated_at')) or meta['migrated_at'] != record['migrated_at']:
            raise ValueError('invalid historical migration timestamp')
        unknowns = record['unknowns']
        if not unknowns or any(not isinstance(reason, str) or not reason.strip() for reason in unknowns.values()):
            raise ValueError('historical unknown is missing a reason')
        actual_unknowns = {k for k, v in meta.items() if v == 'unknown'}
        if set(unknowns) != actual_unknowns:
            raise ValueError('historical unknown field registry mismatch')
        if not re.search(r'^## Historical provenance$', text, re.M):
            raise ValueError('historical provenance section is missing')
        for key, reason in unknowns.items():
            if f'- `{key}`: unknown. {reason}' not in text:
                raise ValueError(f'historical unknown {key} is missing a reason in note')
        if relative != original:
            # A rename based on migration time must say that time is unknown.
            stamp = datetime.fromisoformat(meta['migrated_at']).strftime('%Y-%m-%d_%H%M')
            if not path.name.startswith(stamp + '_legacy-') or 'historical_note_time' not in unknowns:
                raise ValueError('historical filename does not identify migration time')
    except (OSError, ValueError, KeyError, TypeError) as error:
        errors.append(str(error))
    return errors


def check(root, paths=None):
    root = root.resolve()
    selected = [root / p for p in paths] if paths else [p for role in ['reviews', 'eng', 'test'] for p in (root / 'docs/agents' / role).glob('*.md') if p.name != 'README.md']
    failures = []
    for path in selected:
        if not path.resolve().is_relative_to(root) or path.is_symlink():
            failures.append(f'{path}: unsafe note path')
            continue
        try:
            failures.extend(f'{path.relative_to(root)} {error}' for error in validate_note(root, path))
        except (OSError, ValueError) as error:
            failures.append(f'{path}: {error}')
    return {'verdict': 'FAIL' if failures else 'PASS', 'scope': 'role-notes', 'checked': len(selected), 'reason': failures}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('--json', action='store_true')
    parser.add_argument('paths', nargs='*')
    args = parser.parse_args()
    result = check(args.root, args.paths)
    if args.json:
        print(json.dumps(result, ensure_ascii=False))
    else:
        for reason in result['reason']:
            print('FAIL: ' + reason)
    return int(result['verdict'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())
