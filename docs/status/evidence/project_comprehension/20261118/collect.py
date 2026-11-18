"""Static comprehension census. Counts locate leads; they do not judge design."""
import ast
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[5]
OUT = Path(__file__).resolve().parent
EXCLUDE = {'vendor', '__pycache__', '.pytest_cache', 'node_modules'}
CODE_SUFFIXES = {'.py', '.cpp', '.hpp', '.h', '.cc', '.c'}
WIRE_SUFFIXES = {'.msg', '.srv', '.action'}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def category(path):
    if any(p in ('test', 'tests') for p in path.parts) or path.name.startswith('test_'):
        return 'test'
    return 'launch' if 'launch' in path.parts else 'runtime'


def module_name(path, package):
    parts = path.relative_to(package).with_suffix('').parts
    if parts[-1] == '__init__':
        parts = parts[:-1]
    if parts and parts[0] in ('scripts', 'test', 'tests', 'launch'):
        return None
    return '.'.join(parts)


def main():
    if (OUT/'inventory.json').exists():
        raise SystemExit('inventory already exists; preserve original collection')
    packages, files, parses, nodes = [], [], {}, {}
    skipped = []
    for manifest in sorted((ROOT/'src').glob('*/package.xml')):
        package = manifest.parent
        if package.name == 'vendor':
            continue
        tree = ET.parse(manifest).getroot()
        row = dict(name=tree.findtext('name'), path=str(package.relative_to(ROOT)),
                   dependencies=sorted({n.text for n in tree if n.tag.endswith('depend') and n.text}),
                   manifest_sha256=digest(manifest))
        packages.append(row)
        for path in sorted(package.rglob('*')):
            if not path.is_file() or EXCLUDE.intersection(path.relative_to(package).parts):
                continue
            if path.suffix not in CODE_SUFFIXES | WIRE_SUFFIXES:
                continue
            text = path.read_text(encoding='utf-8')
            record = dict(path=str(path.relative_to(ROOT)), package=row['name'],
                          kind=category(path), suffix=path.suffix, lines=len(text.splitlines()),
                          sha256=digest(path))
            files.append(record)
            if path.suffix != '.py':
                continue
            try:
                parsed = ast.parse(text, filename=record['path'])
            except SyntaxError as error:
                skipped.append(dict(path=record['path'], error=str(error)))
                continue
            parses[record['path']] = parsed
            name = module_name(path, package)
            if name and record['kind'] == 'runtime':
                nodes[name] = record['path']
            elif path.parent.name == 'scripts' and record['kind'] == 'runtime':
                nodes.setdefault(path.stem, record['path'])
            functions = [n for n in ast.walk(parsed) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
            record['function_count'] = len(functions)
            record['largest_functions'] = sorted([
                dict(name=n.name, line=n.lineno, lines=n.end_lineno-n.lineno+1,
                     arguments=len(n.args.args)+len(n.args.kwonlyargs)) for n in functions
            ], key=lambda x: -x['lines'])[:5]
            record['dynamic_attribute_calls'] = sum(
                isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                and n.func.id in ('getattr', 'setattr', 'hasattr') for n in ast.walk(parsed))
            record['classes'] = []
            for cls in (n for n in ast.walk(parsed) if isinstance(n, ast.ClassDef)):
                attributes = Counter(n.attr for n in ast.walk(cls)
                                     if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name)
                                     and n.value.id == 'self')
                written = sorted({n.attr for n in ast.walk(cls)
                                  if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
                                  and isinstance(n.value, ast.Name) and n.value.id == 'self'})
                methods = [n for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
                record['classes'].append(dict(name=cls.name, line=cls.lineno,
                    lines=cls.end_lineno-cls.lineno+1, methods=len(methods),
                    self_attributes=len(attributes), written_attributes=written))
    inverse = {path: name for name, path in nodes.items()}
    edges = set()
    for path, parsed in parses.items():
        if path not in inverse:
            continue
        module = inverse[path]
        parent = module if Path(path).name == '__init__.py' else module.rpartition('.')[0]
        for n in ast.walk(parsed):
            targets = []
            if isinstance(n, ast.Import):
                targets = [alias.name for alias in n.names]
            elif isinstance(n, ast.ImportFrom):
                base = n.module or ''
                if n.level:
                    pieces = parent.split('.')
                    base = '.'.join(pieces[:len(pieces)-n.level+1] + ([base] if base else []))
                targets = [base] + [base+'.'+alias.name for alias in n.names]
            for target in targets:
                if target in nodes and nodes[target] != path:
                    edges.add((path, nodes[target]))
    outgoing, incoming = defaultdict(set), defaultdict(set)
    for source, target in edges:
        outgoing[source].add(target)
        incoming[target].add(source)
    for record in files:
        record['internal_import_fanout'] = len(outgoing[record['path']])
        record['internal_import_fanin'] = len(incoming[record['path']])
    totals = Counter()
    for record in files:
        totals[record['kind']+':'+record['suffix']] += 1
    result = dict(packages=packages, files=files, totals=dict(totals),
                  parse_failures=skipped, static_import_edges=[list(e) for e in sorted(edges)],
                  limitations=['runtime includes retained tools; not proof of reachability',
                    'imports include conditional/type-checking imports and miss dynamic loading',
                    'module graph is import-level, not function-call graph',
                    'line/attribute counts are leads, not a complexity or quality score',
                    'vendor/generated/cache excluded; untracked workspace inputs included'])
    (OUT/'inventory.json').write_text(json.dumps(result, indent=2)+'\n')
    runtime = [r for r in files if r['kind'] == 'runtime' and r['suffix'] in CODE_SUFFIXES]
    print(json.dumps(dict(packages=len(packages), files=len(files), totals=dict(totals),
        parse_failures=skipped, edges=len(edges), largest_runtime=[
            {k:r[k] for k in ('path','lines','internal_import_fanout')} for r in sorted(runtime,key=lambda r:-r['lines'])[:14]]),indent=2))


if __name__ == '__main__':
    main()
