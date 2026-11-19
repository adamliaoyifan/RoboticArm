"""Exact observed geometry reuse preserves proposals, unknowns and logical work."""
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import statistics
import time

import numpy as np
import pytest

from luggage_planning.joint_operation import contact_search
from luggage_planning.joint_operation.candidates import propose_contacts
from luggage_planning.joint_operation.contact_search import ContactSearchCache
from luggage_planning.placement_prior.contracts import Transform
from test_directed_suction_quality import context_inputs


def arguments(yaw=0.):
    return dict(query_id='search', world_from_place_box=Transform(
        (.8, -.8, .85), (0., 0., math.sin(yaw/2), math.cos(yaw/2))),
        desired_world_from_tool=Transform((0., -.8, 1.), (1., 0., 0., 0.)),
        max_center_checks=64, max_proposals=4)


def domain_case(kind):
    domain, _, model = context_inputs()
    cells = domain.cells().copy()
    if kind == 'hole':
        cells[35:65, 20:50] = False
    elif kind == 'edge':
        cells[:35, :] = False
        cells[:, :20] = False
    elif kind == 'unknown':
        cells[:] = False
    elif kind == 'tilt':
        tilt = .02
        domain = replace(domain, v_axis_world=(0., math.cos(tilt), math.sin(tilt)),
            normal_world=(0., -math.sin(tilt), math.cos(tilt)))
    elif kind == 'too_small':
        cells = np.ones((10, 10), dtype=bool)
        domain = replace(domain, shape=cells.shape, support=cells.astype(np.uint8).tobytes())
    return replace(domain, support=cells.astype(np.uint8).tobytes()), model


@pytest.mark.parametrize('kind', ['complete', 'hole', 'edge', 'unknown', 'tilt', 'too_small'])
@pytest.mark.parametrize('yaw', [0., .123, math.pi/2])
def test_repeated_search_preserves_every_proposal_field(kind, yaw, monkeypatch):
    domain, model = domain_case(kind)
    args = arguments(yaw)
    expected = tuple(propose_contacts(domain, model, **args))
    cache = ContactSearchCache()
    actual_calls = []
    original = contact_search.check_observed_contact_footprint
    def counted(*args):
        actual_calls.append(args[2].tobytes())
        return original(*args)
    monkeypatch.setattr(contact_search, 'check_observed_contact_footprint', counted)
    for _ in range(3):
        assert tuple(propose_contacts(domain, model, search_cache=cache, **args)) == expected
    counts = cache.stats()
    assert counts['projection_computations'] == 1
    assert counts['predicate_computations'] == len(actual_calls)
    assert len(actual_calls) == len(set(actual_calls))
    checked = sum(item.checked_centres for item in expected)
    assert counts['predicate_computations']+counts['predicate_hits'] == 3*checked
    if checked:
        assert counts['predicate_hits'] >= 2*checked
    if kind in ('unknown', 'too_small'):
        assert expected[0].unresolved_probe is not None
        args['query_id'] = 'new-request-query'
        fresh = tuple(propose_contacts(domain, model, search_cache=cache, **args))
        assert fresh == tuple(propose_contacts(domain, model, **args))
        assert fresh[0].unresolved_probe.query_id == 'new-request-query:0'


def test_exact_domain_model_yaw_and_centres_never_alias():
    domain, model = domain_case('complete')
    cache = ContactSearchCache()
    original = cache.bind(domain, model, 0.)
    assert cache.bind(replace(domain), model, 0.) is original
    assert cache.bind(replace(domain, stamp_ns=domain.stamp_ns+1), model, 0.) is not original
    changed_cells = bytearray(domain.support)
    changed_cells[0] = 0
    assert cache.bind(replace(domain, support=bytes(changed_cells)), model, 0.) is not original
    assert cache.bind(domain, model, np.nextafter(0., 1.)) is not original
    original.coverage((.1, .1))
    original.coverage((np.nextafter(.1, 1.), .1))
    assert cache.stats()['predicate_computations'] == 2
    assert cache.stats()['grid_computations'] == 3
    assert cache.stats()['grid_hits'] == 1
    model.footprint_size_xy_m = (model.footprint_size_xy_m[0]+.01, model.footprint_size_xy_m[1])
    changed = cache.bind(domain, model, 0.)
    assert changed is not original
    assert original.model.footprint_size_xy_m != model.footprint_size_xy_m
    model.identity_hash = 'wrong-model'
    with pytest.raises(ValueError, match='matching rectangular'):
        cache.bind(domain, model, 0.)


def test_changed_target_reuses_geometry_but_keeps_target_order():
    domain, model = domain_case('complete')
    cache = ContactSearchCache()
    first = tuple(propose_contacts(domain, model, search_cache=cache, **arguments()))
    args = arguments()
    args['desired_world_from_tool'] = Transform((1.5, -.8, 1.), (1., 0., 0., 0.))
    second = tuple(propose_contacts(domain, model, search_cache=cache, **args))
    assert second == tuple(propose_contacts(domain, model, **args))
    assert first[0].center_uv_top_m != second[0].center_uv_top_m
    assert cache.stats()['projection_computations'] == 1


@pytest.mark.parametrize('cached', [False, True])
def test_interrupted_scan_reports_actual_attempts_and_can_resume(cached, monkeypatch):
    domain, model = domain_case('hole')
    args = arguments()
    args['max_center_checks'] = 8
    args['desired_world_from_tool'] = Transform((.7, -.85, 1.), (1., 0., 0., 0.))
    expected = tuple(propose_contacts(domain, model, **args))
    calls = []
    original = contact_search.check_observed_contact_footprint
    def counted(*args):
        calls.append(args[2].tobytes())
        return original(*args)
    monkeypatch.setattr(contact_search, 'check_observed_contact_footprint', counted)
    from luggage_planning.joint_operation import candidates
    monkeypatch.setattr(candidates, 'check_observed_contact_footprint', counted)
    cache = ContactSearchCache() if cached else None
    # Both first checks are rejected: pause must not require successful output.
    resumed = False
    stream = propose_contacts(domain, model, search_cache=cache,
        stop_requested=lambda: len(calls) >= 2 and not resumed, **args)
    interrupted = next(stream)
    assert interrupted.reason == 'CONTACT_SEARCH_INTERRUPTED'
    assert interrupted.checked_centres == 2
    assert interrupted.unresolved_probe is None
    still_paused = next(stream)
    assert still_paused.reason == 'CONTACT_SEARCH_INTERRUPTED'
    assert still_paused.checked_centres == 0
    assert len(calls) == 2
    resumed = True
    remaining = tuple(stream)
    assert len(calls) == 8
    assert len(set(calls)) == 8  # Uncached arm proves no restarted centre scans.
    assert sum(p.checked_centres for p in remaining)+2 == args['max_center_checks']
    assert (replace(remaining[0], checked_centres=remaining[0].checked_centres+2),)+remaining[1:] == expected
    if cached:
        assert cache.stats()['projection_computations'] == 1
        assert cache.stats()['projection_hits'] == 0  # Ordering/geometry cursor retained too.


def run_large_replay(output):
    """Explicit synthetic equal-work benchmark; no historical/live quality claim."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    domain, model = domain_case('complete')
    shape = (600, 600)
    domain = replace(domain, shape=shape, cell_size_m=.002,
        origin_uv_top_m=(-.6, -.6), support=bytes([1])*math.prod(shape))
    np.savez_compressed(output/'input.npz', support=domain.cells())
    metadata = asdict(domain)
    metadata.pop('support')
    args = arguments(.123)
    (output/'input.json').write_text(json.dumps(dict(domain=metadata, model=model.as_dict(),
        arguments={key: asdict(value) if isinstance(value, Transform) else value
            for key, value in args.items()}, repeats=3, scans_per_arm=8), indent=2))
    expected = tuple(propose_contacts(domain, model, **args))
    results = []
    for repetition in range(3):
        for cached in ([False, True] if repetition % 2 == 0 else [True, False]):
            cache = ContactSearchCache() if cached else None
            start = time.perf_counter()
            actual = [tuple(propose_contacts(domain, model, search_cache=cache, **args))
                for _ in range(8)]
            elapsed = time.perf_counter()-start
            assert all(item == expected for item in actual)
            results.append(dict(repetition=repetition, cached=cached, elapsed_s=elapsed,
                checked_centres=sum(p.checked_centres for item in actual for p in item),
                cache_stats=cache.stats() if cache else None))
    medians = {str(cached): statistics.median(r['elapsed_s'] for r in results if r['cached']==cached)
        for cached in (False, True)}
    ratio = medians['True']/medians['False']
    summary = dict(workload='synthetic directly observed 600x600 grid, identical target, 8 scans',
        paired_repetitions=3, results=results, median_seconds=medians, ratio=ratio,
        proposal_parity=True, proposals=[asdict(p) for p in expected],
        historical_replay='not_evaluated: no archived inputs supplied')
    (output/'summary.json').write_text(json.dumps(summary, indent=2))
    assert ratio < 1., summary
    return summary
