"""Synthetic Markdown inputs for real-entry gate controls, never run evidence."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

SOURCE_ROOT = Path(__file__).resolve().parents[2]
REGISTRY_DIR = Path('scripts/agent_contract/registry/agent_contract_repair_20261117')
NOTE = Path('docs/agents/eng/2026-11-01_1200_fixture.md')
NORMAL = '''# 2026-11-01 -- Synthetic control

- role: eng
- agent: fixture-worker
- model: fixture-model
- cli: codex
- status: open
- parent: CONTROL
- subtask: IMPORT
- base_revision: 1111111111111111111111111111111111111111
- started_at: 2026-11-01T12:00:00+08:00
- completed_at: n/a

## Summary

Synthetic control, not production evidence.

## Requirement

Exercise the Markdown boundary.

## Result

Open; no pass assertion.

## Pointers

- none
'''


def build_fixture(root, case):
    (root / 'scripts/agent_contract').mkdir(parents=True)
    for relative in ['scripts/check_agent_contract.sh', 'scripts/agent_contract/check_notes.py']:
        shutil.copy2(SOURCE_ROOT / relative, root / relative)
    subprocess.run(['git', 'init', '-q', str(root)], check=True, capture_output=True)
    (root / NOTE).parent.mkdir(parents=True)
    text = NORMAL
    if case == 'missing-field':
        text = text.replace('- agent: fixture-worker\n', '')
    elif case == 'invalid-status':
        text = text.replace('- status: open', '- status: blocked')
    elif case == 'forged-import':
        text = text.replace('- role: eng', '- historical_import: agent-contract-20261117\n- role: eng')
        (root / REGISTRY_DIR).mkdir(parents=True)
        (root / REGISTRY_DIR / 'imports.json').write_text(json.dumps({'schema': 'agent-historical-imports-v1', 'id': 'agent-contract-20261117', 'notes': {}}))
    elif case == 'unknown-without-import':
        text = text.replace('- started_at: 2026-11-01T12:00:00+08:00', '- started_at: unknown')
    elif case != 'healthy':
        if case not in {'historical-healthy', 'missing-reason', 'missing-note-reason', 'wrong-digest', 'outside-baseline', 'missing-marker'}:
            raise ValueError('unknown control case: ' + case)
        directory = root / REGISTRY_DIR
        directory.mkdir(parents=True)
        original = NORMAL.replace('- started_at: 2026-11-01T12:00:00+08:00\n', '')
        original_path = directory / 'originals' / NOTE
        original_path.parent.mkdir(parents=True)
        original_path.write_text(original)
        digest = hashlib.sha256(original.encode()).hexdigest()
        reason = 'Original lacks a claim timestamp; no unique lifecycle event is available.'
        text = NORMAL.replace('- started_at: 2026-11-01T12:00:00+08:00', '- started_at: unknown')
        text = text.replace('- role: eng', '- historical_import: agent-contract-20261117\n- migrated_at: 2026-11-17T23:00:00+08:00\n- role: eng')
        text += '\n## Historical provenance\n\n- `started_at`: unknown. ' + reason + '\n'
        record = {'original_path': str(NOTE), 'original_sha256': digest,
                  'migrated_at': '2026-11-17T23:00:00+08:00', 'unknowns': {'started_at': reason}}
        baseline = {'originals': [{'path': str(NOTE), 'sha256': digest}]}
        findings = {'findings': [{'file': str(NOTE), 'issue': 'missing started_at'}]}
        if case == 'missing-reason':
            record['unknowns']['started_at'] = ''
        elif case == 'missing-note-reason':
            text = text.replace('- `started_at`: unknown. ' + reason, '')
        elif case == 'wrong-digest':
            original_path.write_text(original + 'tampered\n')
        elif case == 'outside-baseline':
            findings['findings'] = []
        elif case == 'missing-marker':
            text = text.replace('- historical_import: agent-contract-20261117\n', '')
        registry = {'schema': 'agent-historical-imports-v1', 'id': 'agent-contract-20261117',
                    'baseline': 'baseline.json', 'findings': 'findings.json', 'notes': {str(NOTE): record}}
        for name, value in [('imports.json', registry), ('baseline.json', baseline), ('findings.json', findings)]:
            (directory / name).write_text(json.dumps(value))
    (root / NOTE).write_text(text)
    return NOTE


def run_gate(root):
    return subprocess.run(['bash', 'scripts/check_agent_contract.sh', '--notes-json', str(NOTE)], cwd=root, text=True, capture_output=True, timeout=30)
