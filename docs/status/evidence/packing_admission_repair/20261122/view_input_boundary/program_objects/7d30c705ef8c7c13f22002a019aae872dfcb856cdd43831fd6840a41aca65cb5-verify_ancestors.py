#!/usr/bin/env python3
"""Verify all sealed prior generations read-only, one subprocess at a time."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent
rows = []
for name in ('engineering', 'observation_followup', 'viewpoint_followup', 'partial_view_followup',
             'coupled_view_followup', 'preview_map_followup', 'balanced_view_followup',
             'view_intent_implementation'):
    path = ROOT.parent/name
    result = subprocess.run(['/usr/bin/python3', str(path/'seal_evidence.py'), '--verify'],
        capture_output=True, text=True, env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'), timeout=120)
    rows.append(dict(root=str(path), exit=result.returncode, stdout=result.stdout, stderr=result.stderr,
        manifest_sha256=hashlib.sha256((path/'manifest.sha256').read_bytes()).hexdigest()))
    assert result.returncode == 0, name
(ROOT/'ancestor_verification.json').write_text(json.dumps(rows, indent=2)+'\n')
print(json.dumps(dict(ancestors=len(rows), all_verified=True)))
