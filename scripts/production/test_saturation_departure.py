from copy import deepcopy
from pathlib import Path

import pytest

from chain_records import iter_rows, transition_steps
from chain_vacuum import check_vacuum, read
from luggage_newton.assets import CARGO_MESH


WORLD = (Path(__file__).resolve().parents[2]/'docs/status/evidence/sim-mainline'
         /'closure_w2_10r.20261224_5feb1513/R01/world')


@pytest.fixture
def departure():
    if not WORLD.is_dir() or not all(Path(name).is_file() for name in read(WORLD/'hello.json')['loaded']
                                     if name.endswith('/' + CARGO_MESH)):
        pytest.skip('R01 diagnostics or pinned assets not installed')
    truth = list(iter_rows(WORLD/'truth_pickup.jsonl'))
    held = check_vacuum(WORLD, [p['arrival'] for p in truth], truth, 0)
    rows = {r['seq']: r for r in transition_steps(WORLD, [dict(seq=i) for i in (6260, 7744, 15126, 26991)])}
    return held, rows


def test_platform_departure_is_reset_only_at_next_attachment(departure):
    held, rows = departure
    for row in rows.values():
        held.step(row)


def test_return_to_original_contact_after_clearance_is_rejected(departure):
    held, rows = departure
    for seq in (6260, 6261, 7744, 7745):
        held.step(rows[seq])
    returned = deepcopy(rows[6261])
    returned.update(seq=7746, sim_ns=7746*returned['dt_ns'])
    assert returned['payload_clearance']['gap_m'] > 0
    with pytest.raises(ValueError, match='PLATFORM.*7746'):
        held.step(returned)


def test_release_while_still_on_pickup_platform_is_rejected(departure):
    held, rows = departure
    held.step(rows[6260])
    held.step(rows[6261])
    with pytest.raises(ValueError, match='PLATFORM.*15126'):
        held.step(dict(rows[6261], seq=15126))
