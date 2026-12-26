"""Audit sealed logs after the native stack has stopped."""
import pytest

from .audit_held import check_certificates, check_path, check_release, read
from .audit_raised import audit_raised
from .held_trial import save


@pytest.fixture(scope='module')
def recorded():
    # The outer fixture runs after native_stack has joined and sealed the wire log.
    cases = []
    yield cases
    for stack, row, snapshot, base, report in cases:
        path = stack.directory
        folder = path/row['label']
        manifest = read(path/'manifest.json')
        assert manifest['worker_joined'] and manifest['teardown_exit_codes'] == [0, 0, 0]
        route = read(folder/'path.json')
        check_path(stack.model, read(folder/'initial.json'), row, route)
        check_release(folder, row, route, read(folder/'feedback.json'))
        if report:
            save(folder/'audit.json', audit_raised(path, row, snapshot, base, report))
        else:
            checks = manifest['records'][row['record_begin']:row['record_end']]
            check_certificates(path, checks, row, route, read(folder/'feedback.json'))
            save(folder/'audit.json', dict(route=route['digest'], verified=True))
