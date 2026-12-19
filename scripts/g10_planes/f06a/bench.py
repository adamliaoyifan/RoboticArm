"""Separate fresh processes per case for the unchanged query and selected-plane timings."""
import json
from pathlib import Path
import resource
import sys
from time import monotonic_ns

from peak import inputs, enumerate_native


def measure(mode, case):
    snap, surface, sizes = inputs()
    dims = sizes[case]
    if mode == 'perf':
        enumerate_native(snap, {case: dims})
        data = json.loads(Path('peak.json').read_text())[case]
        assert data['count'] == {'A': 64488, 'B': 68256}[case] and not data['accepted']
        times = {'native': data['seconds']}
    else:
        import yaml
        from luggage_planning.placement_prior.plane_study import select_plane, study_plane
        pad = yaml.safe_load(Path('/input/attachment.yaml').read_text())['planar_padding_m']
        times = {}
        for plane in (3, 1):
            selected = select_plane(surface, plane)
            start = monotonic_ns()
            study = study_plane(snap, selected, dims, padding_m=pad)
            times['P'+str(plane)] = (monotonic_ns()-start)/1e9
            assert study.ranked and study.shortlist
            Path(f'P{plane}.json').write_text(json.dumps([v.window.key for v in study.ranked]))
    result = dict(case=case, seconds=times, peak_rss_kib=resource.getrusage(0).ru_maxrss)
    Path('timing.json').write_text(json.dumps(result))
    print(result, flush=True)


if __name__ == '__main__':
    measure(*sys.argv[1:])
