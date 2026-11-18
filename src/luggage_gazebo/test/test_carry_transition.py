"""Transaction ordering, deadlines and no retry across injected actuator ports."""
import xml.etree.ElementTree as ET

import pytest

from luggage_gazebo import carry_transition
from luggage_gazebo.carry_transition import CarryTransitionCoordinator


SDF = '<sdf><model name="box"><static>true</static><link name="suitcase_link"/></model></sdf>'


def test_prepare_reserves_before_replacement_and_confirms_with_same_deadline():
    events = []
    now = [100.]

    class Attachment:
        def require_replaceable(self, model):
            events.append('guard')
        def reserve(self, model):
            events.append('reserve')
        def record_replacement(self, report):
            events.append('evidence')
        def attach(self, model, *, deadline):
            assert deadline == 112.
            events.append('attach')

    def replace(sdf, budget):
        assert budget == 12.
        assert ET.fromstring(sdf).findtext('model/static') == 'false'
        now[0] += 5.
        events.append('replace')
        return dict(success=True, reason='READY')

    coordinator = CarryTransitionCoordinator(Attachment(), clock=lambda: now[0])
    assert coordinator.prepare('box', carrying=True, sdf_factory=lambda: SDF, replace=replace,
                               record=lambda report: events.append('trace'))['success']
    assert events == ['guard', 'reserve', 'replace', 'evidence', 'trace', 'attach']


@pytest.mark.parametrize('fails', [False, True])
def test_release_reuses_result_and_never_repeats_ambiguous_mutation(monkeypatch, fails):
    calls = []
    def release(**kwargs):
        calls.append('replace')
        if fails:
            raise TimeoutError('unknown release outcome')
        return dict(success=True, reason='READY', trace=[])
    monkeypatch.setattr(carry_transition, 'release_model', release)
    coordinator = CarryTransitionCoordinator(None)
    request = dict(model='box', generation=2, identity=lambda: ('box', 2),
                   sdf_factory=lambda: SDF, probe=None, delete=None, create=None)
    first = coordinator.release(**request)
    assert first['success'] is not fails
    assert coordinator.release(**request) == first
    assert calls == ['replace']
    first['success'] = 'caller mutation'
    if not fails:
        first['trace'].append('caller mutation')
        assert coordinator.release(**request)['trace'] == []
    assert coordinator.release(**request)['success'] is not fails


def test_release_budget_covers_detach_and_sdf_generation(monkeypatch):
    now = [100.]
    class Attachment:
        def detach(self, model, *, deadline):
            assert deadline == 109.
            now[0] += 4.
    def sdf_factory():
        now[0] += 1.
        return SDF
    def release(**kwargs):
        assert kwargs['timeout'] == 4.
        return dict(success=True, reason='READY')
    monkeypatch.setattr(carry_transition, 'release_model', release)
    coordinator = CarryTransitionCoordinator(Attachment(), clock=lambda: now[0])
    assert coordinator.release(model='box', generation=2, identity=lambda: ('box', 2),
        sdf_factory=sdf_factory, probe=None, delete=None, create=None)['success']


def test_wrong_release_identity_never_reads_sdf_or_mutates():
    def forbidden():
        pytest.fail('wrong identity reached actuator preparation')
    coordinator = CarryTransitionCoordinator(None)
    result = coordinator.release(model='box', generation=2, identity=lambda: ('box', 3),
        sdf_factory=forbidden, probe=None, delete=None, create=None)
    assert result['reason'] == 'RELEASE_INSTANCE_MISMATCH'


def test_carry_budget_includes_sdf_generation():
    now = [100.]
    def sdf_factory():
        now[0] += 3.
        return SDF
    def replace(sdf, budget):
        assert budget == 9.
        return dict(success=True, reason='READY')
    coordinator = CarryTransitionCoordinator(None, clock=lambda: now[0])
    assert coordinator.prepare('box', carrying=True, sdf_factory=sdf_factory,
        replace=replace, record=lambda report: None)['success']
