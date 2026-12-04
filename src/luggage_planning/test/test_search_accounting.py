"""Behavioural controls for accounting bytes, sharing, cycles and bounded logs."""
from dataclasses import dataclass
from luggage_planning.joint_operation.memory_accounting import (
    retained_size, measure_roots, AccountingDiagnostics,
)


def test_roots_preserve_shared_and_cyclic_graph_size():
    @dataclass
    class Paths:
        values: object
    shared = [float(i) for i in range(100)]
    cycle = [shared]
    cycle.append(cycle)
    roots = (('paths', Paths(shared)), ('trace', cycle), ('alias', shared))
    scan = measure_roots(roots)
    assert scan['bytes'] == retained_size(tuple(value for _, value in roots))
    assert scan['roots']['alias']['bytes'] == 0
    assert scan['roots']['trace']['objects'] == 1
    assert scan['wall_s'] >= 0 and scan['thread_cpu_s'] >= 0


def test_growth_attributed_to_added_paths_not_shared_scene():
    scene = bytes(range(255))*100
    results = []
    roots = (('scene', scene), ('results', results))
    before = measure_roots(roots)
    results.extend([scene, tuple(float(i) for i in range(1000))])
    after = measure_roots(roots)
    assert after['roots']['scene']['bytes'] == before['roots']['scene']['bytes']
    assert after['roots']['results']['bytes'] > before['roots']['results']['bytes']+20000
    assert after['bytes'] == retained_size(tuple(v for _,v in roots))


def test_telemetry_is_bounded_and_has_no_clock_sleep():
    diagnostics, trace = AccountingDiagnostics(), []
    for i in range(10000):
        diagnostics.observe(dict(bytes=i, objects=i, roots={}, wall_s=.01,
                                 thread_cpu_s=.009), 'result', trace, {'results':i})
    assert len(trace) == diagnostics.MAX_SAMPLES
    assert diagnostics.data['scans'] == 10000
    assert diagnostics.data['latest']['bytes'] == 9999
    assert abs(diagnostics.data['wall_s']-100.) < 1e-6
    assert diagnostics.data['by_reason']['result']['scans'] == 10000


def test_session_records_cache_hit_scan_without_backend_call():
    from test_search_session import session_fixture, execute
    session, _, _ = session_fixture()
    first = execute(session)
    again = execute(session, consumer='second')
    assert first is again
    report = session.record()
    assert report['counts']['actual_calls'] == 1
    assert report['accounting']['by_reason']['valid_hit']['scans'] == 1
    latest = report['accounting']['latest']
    assert latest['roots']['results']['objects'] > 0
    assert latest['roots']['accounting']['bytes'] > 0
    assert any(row[0] == 'resource_accounting' for row in session.trace)


def test_byte_total_matches_independent_shared_cycle_calculation():
    import sys
    blob = b'one shared payload'
    cycle = [blob]
    cycle.append(cycle)
    roots = (('first', cycle), ('second', blob))
    expected = sys.getsizeof((cycle, blob)) + sys.getsizeof(cycle) + sys.getsizeof(blob)
    assert measure_roots(roots)['bytes'] == expected
