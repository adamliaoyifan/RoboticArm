"""Resuming route work cannot hide multiple backend calls in one visit."""
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.connection_repair import BoundedConnectionRepair
from luggage_planning.joint_operation.geometric_check import GeometricCheck
from test_aperture_routing import fixture, route
from test_connection_repair import Connector, Checker, ROWS, snapshot, good


def drive(work, count):
    previous, response, stages = count(), None, []
    try:
        while True:
            item = work.send(response)
            assert count() == previous, 'resuming executed a hidden backend call'
            response = item.run()
            assert count() == previous+1, 'one work item must call exactly one backend'
            previous = count()
            stages.append(item.stage)
    except StopIteration as result:
        return result.value, stages
    finally:
        work.close()


def test_aperture_resumes_each_ik_and_connection_without_changing_serial_result():
    expected, _ = route(fixture())
    candidate, ik, connections, router = fixture()
    router.clock = lambda: 0.
    work = router.work(candidate, (-1.5, 0., 1., 0., 0., 6.4), (.2, 0., 1., 0., 0., 6.5),
        request_id='gate', deadline=10., cancelled=lambda: False, trace=[])
    result, stages = drive(work, lambda: len(ik.calls)+len(connections.calls))
    assert result == expected
    assert stages == ['aperture_ik']*3+['connection']*4


def test_connection_repair_retains_checked_prefix_across_five_dispatches():
    connector = Connector([GeometricConnection(False, False, 'DEADLINE'), good(), good(ROWS[5:])])
    checker = Checker([GeometricCheck(False, True, 'COLLISION', 6, 7),
                       GeometricCheck(True, True, 'VALID', checked_states=len(ROWS))])
    owner = BoundedConnectionRepair(connector, checker, clock=lambda: 0.)
    work = owner.work(snapshot(), ROWS[0], ROWS[-1], request_id='case',
                      deadline=100., cancelled=lambda: False, trace=[])
    result, stages = drive(work, lambda: len(connector.calls)+len(checker.calls))
    assert result.success and result.positions == ROWS
    assert stages == ['connection', 'connection', 'connection_check', 'connection', 'connection_check']
