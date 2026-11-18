"""Verify this mechanical rename against archived source and measured runs."""
import ast
from collections import Counter
import hashlib
import json
from pathlib import Path
import tarfile
import xml.etree.ElementTree as ET

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[4]
OLD = 'same_planning_content'
renames = json.loads((OUT/'renames.json').read_text())


class Normalize(ast.NodeTransformer):
    def __init__(self, reverse=None):
        self.reverse = reverse

    def visit_Name(self, node):
        if node.id == self.reverse:
            node.id = OLD
        return node

    def visit_alias(self, node):
        if node.name == self.reverse:
            node.name = OLD
        return node

    def visit_FunctionDef(self, node):
        if node.name == self.reverse:
            node.name = OLD
        return self.strip_docstring(node)

    def strip_docstring(self, node):
        self.generic_visit(node)
        if node.body and isinstance(node.body[0], ast.Expr):
            value = node.body[0].value
            if isinstance(value, ast.Constant) and isinstance(value.value, str):
                node.body.pop(0)
        return node

    visit_AsyncFunctionDef = visit_FunctionDef
    visit_Module = strip_docstring
    visit_ClassDef = strip_docstring


def normalized(source, reverse=None):
    return ast.dump(Normalize(reverse).visit(ast.parse(source)), include_attributes=False)


with tarfile.open(OUT/'before.tar.gz') as archive:
    for path, rename in renames.items():
        before = archive.extractfile(path).read().decode()
        after = (ROOT/path).read_text()
        assert normalized(before) == normalized(after, rename['new_name']), path

fixture_path = 'src/luggage_mapping/test/test_regions.py'
with tarfile.open(OUT/'fixture_before.tar.gz') as archive:
    original_fixture = archive.extractfile(fixture_path).read().decode()
fixture = (ROOT/fixture_path).read_text()
addition = '    port.static_environment = False  # Match the constructor\'s default policy.\n'
assert fixture.count(addition) == 1
assert normalized(original_fixture) == normalized(fixture.replace(addition, ''))
observer = ast.parse((ROOT/'src/luggage_mapping/luggage_mapping/observer.py').read_text())
constructor = next(n for n in ast.walk(observer) if isinstance(n, ast.FunctionDef) and n.name == '__init__')
keyword_defaults = dict(zip((a.arg for a in constructor.args.kwonlyargs), constructor.args.kw_defaults))
assert ast.literal_eval(keyword_defaults['static_environment']) is False

inventory = json.loads((OUT/'detector_attributes.json').read_text())
detector_bytes = (ROOT/inventory['path']).read_bytes()
assert hashlib.sha256(detector_bytes).hexdigest() == inventory['sha256']
detector = next(n for n in ast.parse(detector_bytes).body if isinstance(n, ast.ClassDef) and n.name == 'LuggageDetector')
attributes = {n.attr for n in ast.walk(detector) if isinstance(n, ast.Attribute)
              and isinstance(n.ctx, ast.Store) and isinstance(n.value, ast.Name) and n.value.id == 'self'}
assert len(attributes) == 93
assert Counter(a['name'] for a in inventory['attributes']) == Counter({a: 1 for a in attributes})
counts = Counter(a['category'] for a in inventory['attributes'])
assert counts == Counter({c['id']: c['count'] for c in inventory['categories']})
assert sum(isinstance(n, ast.If) for n in ast.walk(detector)) == inventory['if_statements'] == 183


def results(phase):
    root = ET.parse(OUT/phase/'tests.xml').getroot()
    cases = {}
    for case in root.iter('testcase'):
        key = (case.attrib['classname'], case.attrib['name'])
        assert key not in cases
        outcome = next((n.tag for n in case if n.tag in ('failure', 'error', 'skipped')), 'pass')
        cases[key] = outcome
    return cases


baseline, after = results('baseline'), results('after')
assert baseline == after and len(after) == 259 and set(after.values()) == {'pass'}
initial = results('before')
assert set(initial) == set(after)
assert [k for k, v in initial.items() if v != 'pass'] == [
    ('src.luggage_mapping.test.test_regions', 'test_complete_capture_uses_region_and_releases_lease[False]'),
    ('src.luggage_mapping.test.test_regions', 'test_complete_capture_uses_region_and_releases_lease[True]')]

remaining_keywords = []
for folder in ('src', 'scripts'):
    for path in (ROOT/folder).rglob('*.py'):
        if OLD not in path.read_text(errors='replace'):
            continue
        for node in ast.walk(ast.parse(path.read_text())):
            assert not (isinstance(node, ast.Name) and node.id == OLD), str(path)
            assert not (isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == OLD), str(path)
            assert not (isinstance(node, ast.alias) and node.name == OLD), str(path)
            assert not (isinstance(node, ast.Attribute) and node.attr == OLD), str(path)
            if isinstance(node, ast.keyword) and node.arg == OLD:
                remaining_keywords.append(dict(path=str(path.relative_to(ROOT)), line=node.lineno))
assert len(remaining_keywords) == 2
assert all(k['path'] == 'src/luggage_planning/test/test_joint_operation_observer_native.py' for k in remaining_keywords)

for readme in ('src/luggage_mapping/README.md', 'docs/README.md'):
    import re
    for target in re.findall(r'\]\(([^)]+)\)', (ROOT/readme).read_text()):
        if '://' not in target and not target.startswith('#'):
            assert (ROOT/readme).parent.joinpath(target.split('#')[0]).exists(), (readme, target)

receipt = dict(renamed_python_files=len(renames), executable_ast_preserved=True,
               fixture_delta='Only constructor-default static_environment=False assignment',
               detector_unchanged=True, classified_attributes=93,
               baseline_passes=259, after_passes=259, test_identity_and_outcomes_equal=True,
               initial_fixture_failures=2, preserved_evidence_keywords=remaining_keywords,
               readme_local_links='pass')
(OUT/'verification.json').write_text(json.dumps(receipt, ensure_ascii=False, indent=2)+'\n')
print(json.dumps(receipt, ensure_ascii=False, indent=2))
