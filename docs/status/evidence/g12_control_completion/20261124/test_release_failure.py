"""X-03: failure to revoke authority cannot undo a physical release receipt.

The physical actuator and RPC transport are controlled doubles. The installed
runtime release coordinator and bounds/invalidation adapter are real consumers.
"""
from types import SimpleNamespace as NS

import pytest

from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.contracts import Transform
from test_release_map_invalidation import geometry


@pytest.mark.parametrize('failure', [TimeoutError, RuntimeError], ids=['rpc-timeout', 'rpc-refusal'])
def test_acknowledged_release_survives_withdrawal_rpc_failure(failure, tmp_path):
    ports = object.__new__(OperationRuntimePorts)
    physical_calls, withdrawals = [], []
    error = failure('CONTROL_WITHDRAWAL_RPC_FAILED')

    def confirm_release(client, request, deadline, stage):
        physical_calls.append((request.enable, deadline, stage))
        return NS(success=True)

    def refuse_withdrawal(source, **kwargs):
        # This assertion is made at the actual failure boundary, before unwind.
        assert ports.released is True
        withdrawals.append((source, kwargs))
        raise error

    ports.vacuum_request = lambda enabled: NS(enable=enabled)
    ports.vacuum_client = object()
    ports.deadline = 5.
    ports.rpc = NS(call=confirm_release)
    ports.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=123)))
    target = Transform((0., 0., .68), (0., 0., 0., 1.))
    ports.plan = NS(world_from_settled_box=target)
    ports.container = Transform((0., 0., 0.), (0., 0., 0., 1.))
    ports.geometry = geometry()
    ports.released = False
    ports.original_source = NS(verified_empty_sha256='a'*64)
    ports.map_port = NS(invalidate_verified_empty=refuse_withdrawal)

    with pytest.raises(failure, match='CONTROL_WITHDRAWAL_RPC_FAILED') as caught:
        ports.release()
    assert caught.value is error  # Failure propagates; no silent success/retry.
    assert ports.released is True
    assert ports.released_target is target
    assert ports.release_stamp_ns == 123
    assert physical_calls == [(False, 5., 'confirm_release')]
    assert len(withdrawals) == 1
    source, kwargs = withdrawals[0]
    assert source is ports.original_source
    assert kwargs['reason'] == 'physical_payload_released'
    assert kwargs['deadline'] == 5.
    assert kwargs['begin_container'] == pytest.approx((-.2, -.1, .53))
    assert kwargs['end_container'] == pytest.approx((.2, .1, .83))
    assert 'occupied' not in kwargs

    import json
    (tmp_path/'release_failure.json').write_text(json.dumps(dict(
        failure_type=failure.__name__, exception_propagated=True, released=ports.released,
        release_stamp_ns=ports.release_stamp_ns, physical_calls=physical_calls,
        withdrawal_calls=len(withdrawals), withdrawal=kwargs), indent=2)+'\n')
