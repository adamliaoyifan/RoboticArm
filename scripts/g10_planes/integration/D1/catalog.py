"""Cold R1948 catalog timing in an installed tree. Validate after timing."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from time import monotonic_ns

import yaml
from luggage_planning.placement_prior import plane_study
from prescan_input import D, INPUT, dimensions, load, world


def measure(snapshot, surface, case, mode, root):
    label = case[-1]
    selection = plane_study.select_plane(surface, int(case[1]))
    size = dimensions(label)
    padding = yaml.safe_load((INPUT/'attachment.yaml').read_bytes())['planar_padding_m']
    tf = world()[2]
    folder = root/case
    folder.mkdir()
    binding = dict(session_id=case, version=1, observation=sha256((INPUT/label).read_bytes()).hexdigest(),
                   map=snapshot.source.content_sha256, mask=selection.mask_sha256)
    if mode != 'parent':
        from luggage_planning.joint_operation.study_catalog import freeze_catalog, publish_catalog

    started = monotonic_ns()
    upright = plane_study.study_plane(snapshot, selection, size, padding_m=padding)
    enumerated = monotonic_ns()
    study = plane_study.append_depth_up(snapshot, upright) if mode == 'four' else upright
    extended = monotonic_ns()
    if mode != 'parent':
        catalog = freeze_catalog(folder, binding, study, tf)
        report = dict(session_id=case, version=1, catalog_id=catalog, diagnostic='SEARCH_PENDING')
        publish_catalog(folder, report)
        (folder/'summary.json').write_text(json.dumps(report))
    ready = monotonic_ns()

    base = json.loads((D/f'{case}-rank.json').read_bytes())
    keys = [p.window.key for p in upright.ranked]
    assert keys == [r['id'] for r in base['ranked']]
    assert [p.window.key for p in upright.shortlist] == base['shortlist']
    count = 2 * len(study.ranked)
    if mode != 'parent':
        items = json.loads((folder/'catalog.json').read_bytes())['items']
        assert len(items) == count == len({item['id'] for item in items})
    if mode == 'four':
        assert count == {'P3-A': 382, 'P3-B': 572, 'P1-A': 4440, 'P1-B': 5738}[case]
    return dict(case=case, upright=len(keys), directed=count, mask=selection.mask_sha256,
                upright_ns=enumerated-started, append_ns=extended-enumerated,
                freeze_publish_ns=ready-extended, ready_ns=ready-started)


if __name__ == '__main__':
    assert Path(plane_study.__file__).is_relative_to(Path.cwd()/'install')
    snap, surface = load()
    out = Path(sys.argv[2])
    for case in ('P3-A', 'P3-B', 'P1-A', 'P1-B'):
        row = measure(snap, surface, case, sys.argv[1], out)
        with (out/'catalog.jsonl').open('a') as log:
            print(json.dumps(row), file=log)
