"""Validate census, archived bytes, finding pointers and report links offline."""
import ast
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import tarfile

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]


def read(name):
    return json.loads((OUT/name).read_text())


def sha(data):
    return hashlib.sha256(data).hexdigest()


inventory = read('inventory.json')
analysis = read('analysis.json')
findings = read('findings.json')
manifest = read('source_manifest.json')
checks = {}
failures = []


def check(name, ok, detail):
    checks[name] = dict(passed=bool(ok), detail=detail)
    if not ok:
        failures.append(name)


# Independent path walk/count; does not import the collection implementation.
paths = set()
totals = Counter()
for package in ROOT.joinpath('src').iterdir():
    if not package.is_dir() or package.name == 'vendor' or not (package/'package.xml').is_file():
        continue
    for path in package.glob('**/*'):
        if not path.is_file() or path.suffix not in {'.py','.cpp','.hpp','.h','.cc','.c','.msg','.srv','.action'}:
            continue
        parts = path.relative_to(package).parts
        if set(parts) & {'vendor','__pycache__','.pytest_cache','node_modules'}:
            continue
        rel = str(path.relative_to(ROOT))
        kind = ('test' if set(parts) & {'test','tests'} or path.name.startswith('test_')
                else 'launch' if 'launch' in parts else 'runtime')
        paths.add(rel)
        totals[kind+':'+path.suffix] += 1
check('independent_inventory', paths == {r['path'] for r in inventory['files']}
      and dict(totals) == inventory['totals'], dict(files=len(paths), totals=dict(totals)))
check('parse_failures', inventory['parse_failures'] == [], inventory['parse_failures'])
check('derived_counts', sum(analysis['counts'].values()) == len(paths)
      and analysis['counts']['workspace_owned:runtime:.py'] == 604
      and analysis['counts']['generated_ikfast:runtime:.cpp'] == 1
      and analysis['counts']['external_dependency_pymoveit2:runtime:.py'] == 25,
      'Raw=1523; derived ownership exclusions explicit; runtime Python=604.')

archive = OUT/manifest['archive']
check('archive_digest', sha(archive.read_bytes()) == manifest['archive_sha256'], manifest['archive_sha256'])
archived = {}
with tarfile.open(archive, 'r:gz') as tar:
    for member in tar.getmembers():
        if not member.isfile():
            failures.append('archive_nonfile')
            continue
        archived[member.name] = tar.extractfile(member).read()
bad_archive = [p for p,h in manifest['files'].items() if sha(archived.get(p,b'')) != h]
check('archived_source_bytes', not bad_archive and set(archived) == set(manifest['files']),
      dict(files=len(archived), mismatches=bad_archive))
drift = [p for p,h in manifest['files'].items()
         if not (ROOT/p).is_file() or sha((ROOT/p).read_bytes()) != h]
check('live_source_drift', not drift, drift)
bad_census = [r['path'] for r in inventory['files']
              if sha(archived.get(r['path'], b'')) != r['sha256']]
check('census_bound_to_archive', not bad_census, bad_census)

bad_pointers = []
for finding in findings:
    for row in finding['evidence']:
        data = archived[row['path']]
        lines = data.decode().splitlines()
        if sha(data) != row['sha256'] or row['anchor'] not in lines[row['line']-1]:
            bad_pointers.append((finding['id'],row['path'],row['line']))
check('findings_evidence', not bad_pointers and [f['id'] for f in findings] == [f'C{i:02}' for i in range(1,11)],
      dict(findings=len(findings), anchors=sum(len(f['evidence']) for f in findings), errors=bad_pointers))

report = ROOT/'docs/status/reviews/PROJECT_COMPREHENSION_AUDIT_20261118.md'
text = report.read_text()
links = re.findall(r'\[[^\]]+\]\(([^)]+)\)', text)
missing = []
for link in links:
    target = link.split('#')[0]
    if not target or '://' in target:
        continue
    path = (report.parent/target).resolve()
    # The result file is this checker's output, created below.
    if path != OUT/'verification.json' and not path.exists():
        missing.append(link)
check('report_local_links', not missing, dict(links=len(links), missing=missing,
      limitation='Checks file targets, not rendered heading anchors.'))
check('report_finding_ids', all(f['id'] in text for f in findings), 'C01-C10 present.')

# Verify the structural examples directly from preserved source, independently
# of serialized AST metrics, and avoid treating counts as quality thresholds.
examples = {}
for suffix, clsname in [('luggage_perception/scripts/luggage_detector_node.py','LuggageDetector'),
        ('luggage_planning/luggage_planning/joint_operation/runtime_ports.py','OperationRuntimePorts')]:
    path = 'src/'+suffix
    tree = ast.parse(archived[path])
    cls = next(n for n in ast.walk(tree) if isinstance(n,ast.ClassDef) and n.name == clsname)
    methods = sum(isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) for n in cls.body)
    attrs = {n.attr for n in ast.walk(cls) if isinstance(n,ast.Attribute) and isinstance(n.ctx,ast.Store)
             and isinstance(n.value,ast.Name) and n.value.id == 'self'}
    examples[clsname] = dict(methods=methods,written_attributes=len(attrs))
check('reviewed_structural_examples', examples == {
    'LuggageDetector':dict(methods=67,written_attributes=93),
    'OperationRuntimePorts':dict(methods=18,written_attributes=51)}, examples)

result = dict(status='pass' if not failures else 'fail',
    checked_at=datetime.now(timezone.utc).isoformat(), checks=checks, failures=failures,
    limitations=['Static audit only; no runtime, human-onboarding or safety/reliability gain evaluated.',
                 'Contract/whitespace command results are recorded separately.'])
(OUT/'verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(result,ensure_ascii=False,indent=2))
raise SystemExit(bool(failures))
