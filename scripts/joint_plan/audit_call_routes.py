#!/usr/bin/env python3
"""Capture repository call evidence without promoting static edges to runtime.

Each record retains its enclosing function and exact source identity. Client
creation, readiness and RPC submission are deliberately separate evidence tiers.
Runtime receipts must come from a captured run, never from this inventory.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[2]
METHOD_TIERS = {'create_service': 'registration', 'ActionServer': 'registration',
    'create_client': 'definition', 'ActionClient': 'definition',
    'wait_for_service': 'readiness', 'wait_for_server': 'readiness',
    'service_is_ready': 'readiness', 'server_is_ready': 'readiness',
    'call_async': 'call', 'send_goal_async': 'call'}


def inventory(root=ROOT):
    records, hashes = [], {}
    for package in ('luggage_planning', 'luggage_packing', 'luggage_sim_runtime', 'luggage_newton'):
        for path in sorted((root/'src'/package).rglob('*.py')):
            if any(p in path.parts for p in ('test', '__pycache__', 'ros1_reference')):
                continue
            relative, data = str(path.relative_to(root)), path.read_bytes()
            hashes[relative] = hashlib.sha256(data).hexdigest()
            tree = ast.parse(data, filename=relative)
            parents = {child: parent for parent in ast.walk(tree) for child in ast.iter_child_nodes(parent)}
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call): continue
                method = node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, 'id', '')
                tier = METHOD_TIERS.get(method)
                if tier is None: continue
                owner, cursor = [], node
                while cursor in parents:
                    cursor = parents[cursor]
                    if isinstance(cursor, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
                        owner.append(cursor.name)
                records.append(dict(path=relative, line=node.lineno,
                    function='.'.join(reversed(owner)), method=method, evidence=tier,
                    expression=ast.unparse(node), runtime_verified=False))
    return dict(schema='call_routes_v1', source_hashes=hashes, edges=records,
        limitation='Static expressions preserve conditions in their source; runtime is not inferred.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = inventory()
    result['revision'] = subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    result['dirty'] = subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).splitlines()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(edges=len(result['edges']), files=len(result['source_hashes']), output=str(args.output))))


if __name__ == '__main__': main()
