"""Single-box selection must bind all perception outputs to the same instance."""
import numpy as np
import pytest

from luggage_perception.pickup_region import PickupRegion
from luggage_perception.semantic_segmenter import LABEL_CARGO, SegmenterOutput


@pytest.mark.parametrize('case', ['single', 'duplicate', 'empty', 'held', 'rejected', 'partial'])
def test_pickup_region(case):
    roi = PickupRegion((640, 360), (150, 140, 470, 345))
    ids = np.zeros((360, 640), 'u2')
    boxes = []

    def add(index, x, y, u, v, score):
        ids[y:v,x:u] = index
        boxes.append(dict(label=LABEL_CARGO, bbox=[x,y,u,v], instance_id=index, confidence=score,
                          accepted=case != 'rejected', held=case == 'held'))

    add(1, 0, 0, 144, 144, .87)
    if case != 'empty':
        add(2, 149 if case == 'partial' else 224, 199, 362, 291, .81)
    if case == 'duplicate':
        add(3, 370, 199, 440, 291, .7)
    frame = SegmenterOutput(1., 'optical', (ids > 0).astype('u1')*LABEL_CARGO, tuple(boxes), ids, {})
    result = roi.apply(frame)
    assert result.stamp == frame.stamp and result.frame_id == frame.frame_id
    expected = (ids == 2) if case == 'single' else np.zeros_like(ids, bool)
    np.testing.assert_array_equal(result.instance_map, expected*2)
    np.testing.assert_array_equal(result.label_map == LABEL_CARGO, expected)
    assert [b['instance_id'] for b in result.detections] == ([2] if case == 'single' else [])
    assert frame.instance_map[0,0] == 1
    with pytest.raises(ValueError, match='IMAGE_SIZE'):
        PickupRegion((1280,720), roi.bbox).apply(frame)


@pytest.mark.parametrize('value', ['0', '-1', '.nan', '.inf', 'false', '"6"'])
def test_invalid_preview_limit_fails_closed(value, tmp_path):
    from luggage_perception.pickup_region import preview_peak_to_valley_m
    config = tmp_path/'preview.yaml'
    config.write_text('max_peak_to_valley_mm: '+value)
    with pytest.raises(ValueError):
        preview_peak_to_valley_m(config)


def test_preview_foam_requires_explicit_boolean(tmp_path):
    from luggage_perception.pickup_region import PreviewSuction
    config = tmp_path/'preview.yaml'
    config.write_text('max_peak_to_valley_mm: null\n')
    assert PreviewSuction.load(config) == PreviewSuction(None, False)
    config.write_text('max_peak_to_valley_mm: 6\nmeasured_foam: true\n')
    assert PreviewSuction.load(config) == PreviewSuction(.006, True)
    for extra in ('measured_foam: "false"', 'bad_option: true', 'measured_foam: 1'):
        config.write_text('max_peak_to_valley_mm: 6\n' + extra)
        with pytest.raises(ValueError):
            PreviewSuction.load(config)
