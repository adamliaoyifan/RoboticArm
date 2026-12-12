"""A changed receipt, deleted candidate or unauthorized permutation must fail."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from research.packing_newton.evaluation.integration import verify_order


@pytest.mark.parametrize('mode', ['learned','hybrid'])
def test_switch_and_receipts(mode):
    ids = list('abcde')
    scope = ids[:4] if mode == 'hybrid' else ids
    order = scope[::-1] + ids[len(scope):]
    model = dict(position_ranker=mode, weights_sha256='WA', manifest_sha256='M')
    inference = dict(position_ranker=mode, window_sha256='W', receipt=model.copy(),
                     scores={k:v for v,k in enumerate(scope)}, policy_order=order)
    row = dict(window=dict(positions=[dict(position_id=id) for id in ids]),
               admission=[dict(id=id,accepted=True) for id in ids], decision=inference,
               window_sha256='W', order=order)
    verify_order(row, model)
    with pytest.raises(ValueError, match='RECEIPT_MISMATCH'):
        verify_order(row, dict(model, weights_sha256='WB'))
    with pytest.raises(ValueError, match='ADMITTED_SET'):
        verify_order(dict(row, admission=row['admission'][1:]), model)
    with pytest.raises(ValueError, match='INCORRECT_ORDER'):
        verify_order(dict(row, order=ids), model)
    with pytest.raises(ValueError, match='UNEXPECTED_INFERENCE'):
        verify_order(row, None)
    verify_order(dict(row, order=ids, decision=None), None)
