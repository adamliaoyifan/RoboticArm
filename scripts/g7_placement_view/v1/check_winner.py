"""Match both J+ recommendations to the original verified automatic placements."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys

archive = Path(os.environ['PRIMARY'])/'docs/status/evidence/g10-algo-71192c84/result/live/plus-live/preparation/study'
expected = {}
for source in archive.glob('*/summary.json'):
    old = json.loads(source.read_bytes())
    expected[old['source']['map_revision']] = old
seen = set()
for source in (Path(sys.argv[1])/'preparation/study').glob('*/summary.json'):
    report = json.loads(source.read_bytes())
    old = expected[report['source']['map_revision']]
    seen.add(report['source']['map_revision'])
    for field in ('diagnostic', 'settled', 'heading', 'production_reason'):
        assert report[field] == old[field], field
    if '--rollback' in sys.argv:
        assert not (source.parent/'catalog.json').exists()
        continue
    raw = (source.parent/'catalog.json').read_bytes()
    assert sha256(raw).hexdigest() == report['catalog_sha256']
    catalog = json.loads(raw)
    winner, = (d for d in catalog['items'] if d['id'] == catalog['recommended_id'])
    targets = json.loads((source.parent/'targets.json').read_bytes())
    row, = (r for r in targets['rows'] if r['display'] == winner)
    assert row['pose']['translation'] == old['settled']
    assert winner['heading'] == old['heading']
assert len(seen) == 2
