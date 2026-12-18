"""Eval-only declared-size fixture: labelled substitution that fails closed."""
import importlib.util
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from std_msgs.msg import String

from luggage_msgs.msg import DetectedLuggage
from luggage_perception.declared_size import (
    INPUT_SOURCE, TOPIC, DeclaredSizeGroundTruth, declared_size, witnessed_receipt,
)


def measured_detection(width=.500, depth=.362, height=.247):
    detection = DetectedLuggage()
    detection.id = 'detected_box'
    detection.width, detection.depth, detection.height = width, depth, height
    detection.height_valid = True
    detection.height_source = DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT
    detection.top_surface_valid = True
    detection.top_surface_pose.position.z = .30
    detection.pose.position.z = .30-height*.5
    detection.aspect_ratio = width/depth
    return detection


def ground_truth(*size, catalog_id='carryon'):
    return dict(catalog_id=catalog_id, command_size=list(size), model_name='box_0001_a')


def test_ground_truth_is_a_dedicated_channel():
    assert TOPIC == '/luggage/perception/size_eval/spawned'


def test_detection_carries_the_declared_size_and_keeps_the_measured_top_face():
    measured = measured_detection()
    declared, receipt = declared_size(measured, ground_truth(.55, .40, .25))
    assert (declared.width, declared.depth, declared.height) == (.55, .40, .25)
    assert declared.id == 'detected_box' and declared is not measured
    assert declared.height_source == DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT
    assert declared.top_surface_valid and declared.top_surface_pose.position.z == .30
    assert declared.pose.position.z == pytest.approx(.30-.25*.5)
    assert declared.aspect_ratio == pytest.approx(.55/.40)
    # The measured input is left untouched.
    assert (measured.width, measured.depth, measured.height) == (.500, .362, .247)
    assert receipt == dict(size_source=INPUT_SOURCE, catalog_id='carryon',
                           declared_dimensions_wdh=[.55, .40, .25],
                           measured_dimensions_wdh=[.500, .362, .247])


@pytest.mark.parametrize('size,reason', [
    ((.40, .50, .32), 'DECLARED_SIZE_MEASUREMENT_MISMATCH'),
    ((.80, .50, 0.), 'DECLARED_SIZE_INVALID'),
    ((.80, .50, float('nan')), 'DECLARED_SIZE_INVALID'),
    ((.80, .50), 'DECLARED_SIZE_INVALID'),
])
def test_ground_truth_that_does_not_describe_the_measured_box_fails_closed(size, reason):
    with pytest.raises(ValueError, match=reason):
        declared_size(measured_detection(), ground_truth(*size))


def test_witness_accepts_only_a_detection_that_already_carries_the_declared_size():
    declared, _ = declared_size(measured_detection(), ground_truth(.55, .40, .25))
    receipt = witnessed_receipt(declared, ground_truth(.55, .40, .25))
    assert receipt['detection_dimensions_wdh'] == [.55, .40, .25]
    assert receipt['measured_dimensions_wdh'] == [.55, .40, .25]
    with pytest.raises(ValueError, match='DECLARED_SIZE_NOT_APPLIED'):
        witnessed_receipt(measured_detection(), ground_truth(.55, .40, .25))


class _Clock:
    now = 1000.

    def __call__(self):
        return self.now


def test_ground_truth_belongs_to_the_announced_box_identity_only():
    clock = _Clock()
    truth = DeclaredSizeGroundTruth(clock=clock)
    assert truth.current() == (None, 'DECLARED_SIZE_GROUND_TRUTH_MISSING')
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.55, .40, .25))))
    assert truth.current() == (None, 'DECLARED_SIZE_IDENTITY_UNKNOWN')
    # Identity first: the box was announced after the truth of the previous box.
    clock.now = 1010.
    truth.on_identity_change()
    assert truth.current() == (None, 'DECLARED_SIZE_GROUND_TRUTH_STALE')
    clock.now = 1010.5
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.70, .45, .28))))
    payload, reason = truth.current()
    assert reason == '' and payload['command_size'] == [.70, .45, .28] and truth.count == 2
    # Truth first: it may lead the identity announcement by a moment.
    clock.now = 1030.
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.80, .50, .32))))
    assert truth.current()[0]['command_size'] == [.80, .50, .32]
    clock.now = 1031.
    truth.on_identity_change()
    assert truth.current()[0]['command_size'] == [.80, .50, .32]
    # A new box without its own truth never inherits the previous one.
    clock.now = 1300.
    truth.on_identity_change()
    assert truth.current() == (None, 'DECLARED_SIZE_GROUND_TRUTH_STALE')
    # A truth that leads its identity by more than the spawner ever does is not its own.
    clock.now = 1500.
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.55, .40, .25))))
    clock.now = 1503.
    truth.on_identity_change()
    assert truth.current() == (None, 'DECLARED_SIZE_GROUND_TRUTH_STALE')


def detector_module():
    path = Path(os.environ.get('ELFIN_TEST_DETECTOR_SCRIPT',
        Path(__file__).parents[1] / 'scripts' / 'luggage_detector_node.py'))
    spec = importlib.util.spec_from_file_location('detector_declared_size_fixture', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fake_node(truth):
    warnings, logs = [], []
    return SimpleNamespace(_declared_size=truth, _declared_size_logged=0,
        _last_declared_size_reason='', _warn_throttled=warnings.append,
        get_logger=lambda: SimpleNamespace(info=logs.append)), warnings, logs


def test_detector_substitutes_only_with_the_fixture_and_a_current_ground_truth():
    apply = detector_module().LuggageDetector._declared_detection
    # Online path: the measured detection is returned untouched.
    node, warnings, logs = fake_node(None)
    online = measured_detection()
    assert apply(node, online) is online and warnings == [] and logs == []
    # A frame without a measured height is never a declared-size input either.
    node, _, _ = fake_node(DeclaredSizeGroundTruth(clock=_Clock))
    top_only = measured_detection()
    top_only.height_valid = False
    assert apply(node, top_only) is top_only
    # Refusals publish no detection at all and name the reason.
    node, warnings, logs = fake_node(DeclaredSizeGroundTruth(clock=_Clock))
    assert apply(node, measured_detection()) is None
    assert node._last_declared_size_reason == 'DECLARED_SIZE_GROUND_TRUTH_MISSING'
    assert any('DECLARED_SIZE_GROUND_TRUTH_MISSING' in line for line in warnings) and logs == []
    clock = _Clock()
    truth = DeclaredSizeGroundTruth(clock=clock)
    truth.on_identity_change()
    clock.now += 1.
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.55, .40, .25))))
    node, warnings, logs = fake_node(truth)
    declared = apply(node, measured_detection())
    assert (declared.width, declared.depth, declared.height) == (.55, .40, .25)
    assert len(logs) == 1 and json.loads(logs[0].split('applied: ', 1)[1]) == dict(
        size_source=INPUT_SOURCE, catalog_id='carryon',
        declared_dimensions_wdh=[.55, .40, .25],
        measured_dimensions_wdh=[.500, .362, .247], ground_truth_messages=1)
    # One receipt per ground truth, not one per frame.
    apply(node, measured_detection())
    assert len(logs) == 1
    # A truth that does not describe the measured box refuses the frame, not the node.
    clock.now += 1.
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.80, .50, .32))))
    assert apply(node, measured_detection()) is None
    assert node._last_declared_size_reason == 'DECLARED_SIZE_MEASUREMENT_MISMATCH'
    assert apply(node, measured_detection(width=.719, depth=.487, height=.316)).width == .80


def test_detector_rebinds_the_ground_truth_when_the_spawner_announces_another_box():
    import threading
    announce = detector_module().LuggageDetector._on_current_box
    clock = _Clock()
    truth = DeclaredSizeGroundTruth(clock=clock)
    fake = SimpleNamespace(_declared_size=truth, _directed_suction_service=None,
        _frozen_suction_service=None, _box_generation=3, _box_id='',
        _gc_on_epoch=lambda: None, _auth_reads=[], _last_selected_stamp=None,
        _join=SimpleNamespace(clear=lambda: None),
        _frame_window=SimpleNamespace(clear=lambda: None),
        _raw_lock=threading.Lock(), _raw_buffer=[], _instance_mask_buffer=[],
        _pipeline=SimpleNamespace(epoch_carry=lambda: None), _view_lock=threading.Lock(),
        _latest_rgb=None, _view_wait=SimpleNamespace(note_box_id=lambda box_id, rgb: False),
        get_logger=lambda: SimpleNamespace(info=lambda message: None))
    first = String(data=json.dumps(dict(schema=2, id='box_0001_a', generation=4)))
    clock.now = 1900.
    announce(fake, first)
    assert truth.identity_changed_at == 1900. and truth.current()[1] == 'DECLARED_SIZE_GROUND_TRUTH_MISSING'
    clock.now = 2000.
    truth.on_ground_truth(String(data=json.dumps(ground_truth(.80, .50, .32))))
    assert truth.current()[0]['command_size'] == [.80, .50, .32]
    # A measured-record refresh of the same box is not a new identity.
    clock.now = 2100.
    announce(fake, first)
    assert truth.identity_changed_at == 1900. and truth.current()[0]['command_size'] == [.80, .50, .32]
    clock.now = 2500.
    announce(fake, String(data=json.dumps(dict(schema=2, id='box_0002_b', generation=5))))
    assert truth.identity_changed_at == 2500. and fake._box_id == 'box_0002_b'
    assert truth.current() == (None, 'DECLARED_SIZE_GROUND_TRUTH_STALE')


def test_mesh_extents_keep_measured_support_and_independent_suction_surface():
    measured = measured_detection(height=.245894539613491)
    measured.pose.position.z = .860014018147705 + measured.height / 2
    measured.top_surface_pose.position.z = .860014018147705 + measured.height
    payload = dict(ground_truth(.55, .4, .25), height_anchor='measured_support')
    declared, receipt = declared_size(measured, payload)
    assert declared.pose.position.z - declared.height / 2 == pytest.approx(.860014018147705)
    assert receipt['measured_support_z_m'] == pytest.approx(.860014018147705)
    assert declared.top_surface_pose == measured.top_surface_pose
    with pytest.raises(ValueError, match='INVALID_ANCHOR'):
        declared_size(measured, dict(payload, height_anchor='other'))
    measured.height_source = DetectedLuggage.HEIGHT_SOURCE_CONFIGURED_SUPPORT
    with pytest.raises(ValueError, match='MEASURED_SUPPORT_REQUIRED'):
        declared_size(measured, payload)
