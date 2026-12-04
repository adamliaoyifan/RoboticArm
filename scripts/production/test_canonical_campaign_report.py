"""Decision controls: failures cannot disappear and quality bands matter."""
import pytest
from canonical_campaign_report import compare_layout, load_hashed, paired_summary


def layout(score, tolerance=90):
    return dict(layout_policy=dict(adjacent_depth_regions=True, area_tolerance_cells=tolerance),
                selected=dict(layout_comparison_key=score))


def test_quality_uses_current_band_not_naive_opening_area():
    old = [False, 0., 1, 0, -2664, -5373, 26, .12, -.08, .06, .72]
    new = [False, 0., 1, 0, -2664, -5329, 26, .07, -.04, .11, .65]
    assert tuple(old) < tuple(new)  # Naive comparison would choose the old point.
    assert compare_layout(layout(old), layout(new))['verdict'] == 'canonical_better'
    assert compare_layout(layout(new), layout(old))['verdict'] == 'canonical_worse'


def test_equal_layout_has_no_label_or_insertion_preference():
    score = [False, 0., 0, 0, -2000, -4000, 1, .1, -.1, .1, .2]
    assert compare_layout(layout(score), layout(score))['verdict'] == 'equal'
    assert compare_layout(layout(score), layout(score, 80))['verdict'] == 'not_evaluated'
    assert compare_layout({}, layout(score))['verdict'] == 'not_evaluated'


def test_timing_requires_two_complete_pairs_and_keeps_failure_out_of_ratio():
    pair = dict(both_certified=True, batched=dict(prepare_callback_wall_s=10.),
                canonical=dict(prepare_callback_wall_s=20.))
    failed = dict(both_certified=False, batched=dict(prepare_callback_wall_s=100.),
                  canonical=dict(prepare_callback_wall_s=1.))
    assert paired_summary([pair, failed])['status'] == 'not_evaluated'
    result = paired_summary([pair, pair, failed])
    assert result['both_certified_pairs'] == 2
    assert result['paired_ratio_median'] == 2.


def test_mutated_receipt_cannot_be_reported(tmp_path):
    path = tmp_path / 'manifest.json'
    path.write_text('{}')
    with pytest.raises(ValueError, match='RECEIPT_HASH_MISMATCH'):
        load_hashed(dict(path=str(path), sha256='0'*64))
