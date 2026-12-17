"""Replay the original frames and checkpoint, then compare to the independent rank archive."""
import json
import os
from pathlib import Path
import sys
from time import monotonic_ns

import yaml
from rclpy.serialization import deserialize_message

from luggage_msgs.msg import DetectionFrame
from luggage_planning.joint_operation.study_catalog import freeze_catalog, publish_catalog, read_catalog
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.plane_study import select_plane, study_plane
from snapshot import restore


def run(root, directed=False):
    archive = Path(os.environ['PRIMARY'])/'docs/status/evidence/g10-local-71192c84/p3-20261217-075347-yrsN/candidate'
    padding = yaml.safe_load((root/'src/luggage_planning/config/attachment_geometry.yaml').read_bytes())['planar_padding_m']
    snapshot, surface = restore(Path('input'), './restore')
    # Non-identity test frame. Archived rankings and keys are in container coordinates.
    transform = Transform((1., 2., 3.), (0., 0., 1., 0.))
    for label in (['P3-B'] if directed else ['P3-A', 'P3-B', 'P1-A', 'P1-B']):
        folder = Path(label)
        folder.mkdir()
        frame = deserialize_message((Path('input')/label[-1]).read_bytes(), DetectionFrame)
        size = frame.box.width, frame.box.depth, frame.box.height
        selection = select_plane(surface, int(label[1]))
        binding = dict(session_id=label, version=2, mask_sha256=selection.mask_sha256)
        started = monotonic_ns()
        study = study_plane(snapshot, selection, size, padding_m=padding)
        catalog_id = freeze_catalog(folder, binding, study, transform)
        summary = dict(binding, catalog_id=catalog_id, diagnostic='NO_FRESH_RETAINED_SUCTION_OBSERVATION')
        publish_catalog(folder, summary)
        elapsed = (monotonic_ns()-started)/1e9
        (folder/'summary.json').write_text(json.dumps(summary))
        reference = json.loads((archive/f'{label}-rank.json').read_bytes())
        assert reference['selection']['mask_sha256'] == selection.mask_sha256
        assert reference['dimensions'] == list(size)
        assert [p.window.key for p in study.shortlist] == reference['shortlist']
        expected = [(p['id'], h, p['production_reason']) for p in reference['ranked']
                    for h in p['headings_deg']]
        rows = read_catalog(folder, catalog_id)['rows']
        view = json.loads((folder/'catalog.json').read_bytes())
        actual = [(r['key'], d['heading'], d['production_reason'])
                  for r, d in zip(rows, view['items'], strict=True)]
        assert [d['rank'] for d in view['items']] == list(range(1, len(expected)+1))
        assert len({d['id'] for d in view['items']}) == len(expected)
        diff = [i for i, pair in enumerate(zip(expected, actual, strict=True)) if pair[0] != pair[1]]
        (folder/'rank-diff.json').write_text(json.dumps(dict(total=len(actual), differences=diff, seconds=elapsed)))
        print(label, len(actual), len(diff), elapsed, flush=True)
        assert not diff and elapsed <= 10.
        if directed:
            from replay_target import ninth_window
            ninth_window(folder, study, view)


if __name__ == '__main__':
    run(Path(sys.argv[1]), '--directed' in sys.argv)
