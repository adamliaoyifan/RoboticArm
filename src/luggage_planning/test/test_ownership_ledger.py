import random
import sys
import pytest
from luggage_planning.joint_operation.ownership_ledger import Allocation, OwnershipLedger


def test_shared_physical_allocation_and_equal_distinct_buffers():
    a = Allocation(bytes(bytearray(b'x'*4096)))
    b = Allocation(bytes(bytearray(b'x'*4096)))
    assert a.value == b.value and a.value is not b.value
    ledger = OwnershipLedger()
    ledger.replace('candidate', (a, a))
    ledger.replace('incumbent', (Allocation(a.value), b))
    assert ledger.payload_bytes == 2*sys.getsizeof(a.value)
    ledger.release('candidate')
    assert ledger.audit()['allocations'] == 2
    ledger.release('incumbent')
    assert ledger.payload_bytes == 0
    ledger.release('incumbent')
    assert ledger.audit()['owners'] == 0


def test_invalid_transaction_does_not_drop_live_owner():
    a = Allocation(b'live')
    ledger = OwnershipLedger()
    ledger.replace('owner', (a,))
    before = ledger.audit()
    with pytest.raises(TypeError): ledger.replace('owner', (Allocation(b'new'), []))
    assert ledger.audit() == before
    with pytest.raises(TypeError): Allocation(bytearray(b'mutable'))


def test_random_owner_replacement_reconciles_and_unchanged_owner_has_zero_delta():
    rng = random.Random(20261209)
    blocks = [Allocation(bytes(bytearray([i])*100)) for i in range(40)]
    ledger = OwnershipLedger()
    owners = {}
    for _ in range(1000):
        owner = str(rng.randrange(12))
        values = rng.sample(blocks, rng.randrange(8))
        owners[owner] = values
        ledger.replace(owner, values)
        expected = {id(a.value): a.value for row in owners.values() for a in row}
        assert ledger.payload_bytes == sum(map(sys.getsizeof, expected.values()))
        ledger.audit()
        before = ledger.updated_references
        ledger.replace(owner, values)
        assert ledger.updated_references == before
    for owner in owners: ledger.release(owner)
    assert ledger.audit()['allocations'] == 0


def test_reservations_metadata_and_payload_reconcile_independently():
    ledger = OwnershipLedger()
    baseline = ledger.total_bytes
    ledger.reserve('rpc', 10000)
    assert ledger.reserved_bytes == 10000 and ledger.total_bytes > baseline+10000
    ledger.reserve('rpc', 12000)
    assert ledger.reserved_bytes == 12000
    ledger.replace('result', (Allocation(b'payload'),))
    ledger.audit()
    before = ledger.audit()
    with pytest.raises(ValueError): ledger.reserve('rpc', -1)
    assert ledger.audit() == before
    ledger.reserve('rpc', 0)
    ledger.release('result')
    row = ledger.audit()
    assert row['payload_bytes'] == row['reserved_bytes'] == 0
    assert row['total_bytes'] == row['metadata_bytes']
    # Container capacity may remain allocated after the last removal.
    assert row['total_bytes'] >= baseline
