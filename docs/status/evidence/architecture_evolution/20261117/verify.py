#!/usr/bin/env python3
"""Check this audit's identities and internal links, never product correctness."""
import hashlib
import json
import pathlib
import re
import subprocess
from collect import ROOT, OUT, BASE


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT)


def main():
    commands = []
    for name in ['commands.json', 'supplement_commands.json', 'final_commands.json', 'boundary_commands.json']:
        commands.extend(json.loads((OUT / name).read_text()))
    probes = {x['id']: x for x in commands}
    assert len(probes) == len(commands), 'duplicate probe identity'
    for command in commands:
        stdout = ROOT / command['stdout']
        assert stdout.is_file() and (ROOT / command['stderr']).is_file()
        assert hashlib.sha256(stdout.read_bytes()).hexdigest() == command['sha256'], command['id']
    commits = json.loads((OUT / 'commits.json').read_text())
    commit_ids = {x['commit'] for x in commits}
    assert len(commit_ids) == 1747 == int(git('rev-list', '--count', BASE))
    snapshot = json.loads((OUT / 'snapshot_manifest.json').read_text())
    assert snapshot['revision'] == BASE and snapshot['regular_files'] == len(snapshot['files']) == 2519
    tree = {}
    for entry in git('ls-tree', '-r', '-z', BASE, '--', 'src', 'scripts', 'docs/architecture', 'docs/CONTEXT.md', '.cursor/rules').split(b'\0'):
        if not entry:
            continue
        metadata, path = entry.split(b'\t', 1)
        mode, kind, oid = metadata.decode().split()
        if mode != '120000':
            assert kind == 'blob'
            tree[path.decode()] = oid
    assert {x['path']: x['git_blob'] for x in snapshot['files']} == tree
    successful_blobs = 0
    for command in commands:
        argv = command['argv']
        if argv[:2] == ['git', 'show'] and len(argv) == 3 and ':' in argv[2] and command['exit_code'] == 0:
            assert git('show', argv[2]) == (ROOT / command['stdout']).read_bytes(), command['id']
            successful_blobs += 1
    ledger = json.loads((OUT / 'ledger.json').read_text())
    cases = ledger['cases']
    assert len(cases) == 24 and len({x['id'] for x in cases}) == 24
    used_profiles = set()
    for case in cases:
        assert case['scope_revision'] == BASE and not case['runtime_removal_verified']
        assert case['historical_purpose'] and case['protected_scope'] and case['prevention']
        for rev in case['origin_commits'] + case['evolution_commits']:
            assert rev in commit_ids, (case['id'], rev)
        for path in case['source_paths']:
            assert git('cat-file', '-t', BASE + ':' + path).strip() == b'blob', (case['id'], path)
        for name in case['proof_probes']:
            assert probes[name]['exit_code'] == 0, (case['id'], name)
        for name in case['required_verification_profiles']:
            used_profiles.add(name)
            profile = ledger['verification_profiles'][name]
            assert profile['verdict'] == 'not_evaluated' and not profile['executed_in_this_audit']
        if case['disposition'] == 'remove_function_candidate':
            assert case['proposed_removal_scope'] and case['required_verification_profiles']
    assert used_profiles == set(ledger['verification_profiles'])
    inventory = json.loads((OUT / 'function_inventory.json').read_text())
    assert len(inventory) == 4 and sum(x['lines'] for x in inventory) == 105
    for row in inventory:
        assert hashlib.sha256(git('show', BASE + ':' + row['path'])).hexdigest() == row['source_sha256']
    report = ROOT / 'docs/status/reviews/ARCHITECTURE_EVOLUTION_AUDIT_20261117.md'
    links = re.findall(r'\]\(([^)]+)\)', report.read_text())
    for link in links:
        assert (report.parent / link).resolve().is_file(), link
    result = dict(verdict='pass', scope='audit identity, proof integrity and document consistency only',
                  revision=BASE, cases=len(cases), reachable_commits=len(commits),
                  commands=len(commands), successful_source_blobs=successful_blobs,
                  snapshot_regular_files=snapshot['regular_files'],
                  selected_diffs=sum('diff-' in x['id'] for x in commands),
                  discovery_missing_paths=[x['id'] for x in commands if x['exit_code'] != 0],
                  removal_variants_executed=0, runtime_verdict='not_evaluated')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
