from pathlib import Path

import numpy as np
import pytest

from luggage_perception.eval.pickup_controls import CompleteView, capture, make_b1_case, make_b2_case
from luggage_perception.eval.pickup_quality import Trace, cross_scan, score_control
from luggage_perception.eval.pickup_samples import model_for


@pytest.mark.parametrize('kind', ('flat','step','restored','defect'))
def test_scoring_on_same_acquisition_and_trace(kind):
    if kind == 'step':
        case, _ = make_b2_case(CompleteView(), 6, 45, 0, 11, 1.)
    else:
        case, _ = make_b1_case(CompleteView(), 0, 0, 0, 11, 1.)
    frame = capture(case, 'missing' if kind == 'defect' else None)
    _, top = frame.fit(require_yaw=False)
    models = {p: model_for(Path(__file__).resolve().parents[3], p) for p in ('g10', 'g4')}
    ev = Trace(models['g10'])
    result, _ = frame.evaluate(ev, top)
    score_control(kind, frame, case, np.pi/4, ev, result)
    if ev.scanned:
        arrays = {}
        cross_scan(frame, ev, ev.scanned[0], models, arrays)
        for first, valid in zip(arrays['g10_first'], arrays['full_support']):
            assert valid
            assert not first or first.startswith('SUCTION_REJECT_')
        np.testing.assert_array_equal(arrays['g10_i'], ev.scanned[0][:,0])
        assert ev.copy_output().accepted == result.accepted
