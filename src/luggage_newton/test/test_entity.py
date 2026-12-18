from dataclasses import replace

import pytest

from luggage_newton.entity import Arrival, Cargo, Measurement


def test_clear_of_old_arrival_cannot_mutate_next_box():
    cargo = Cargo(101)
    first = cargo.spawn()
    with pytest.raises(ValueError, match="occupied"):
        cargo.spawn()
    cargo.clear(first)
    second = cargo.spawn()
    assert second != first and second.generation > first.generation
    for op in (cargo.clear, cargo.finalize, cargo.release):
        for stale in (first, replace(first, generation=second.generation),
                      replace(second, generation=first.generation), Cargo(102).spawn()):
            with pytest.raises(ValueError, match="stale"):
                op(stale)
    assert cargo.current == second
    assert cargo.bodies == (second,)


def test_no_empty_or_unbound_release_and_no_premature_commit():
    cargo = Cargo(10)
    with pytest.raises(ValueError):
        cargo.clear(None)
    with pytest.raises(ValueError):
        cargo.release(Arrival("carryon", 0))
    box = cargo.spawn()
    for op in (cargo.finalize, cargo.release):
        with pytest.raises(ValueError, match="phase"):
            op(box)
    assert cargo.current == box


def test_measurements_do_not_change_physics_identity_or_publish_truth():
    cargo = Cargo(11)
    box = cargo.spawn()
    public = dict(schema=2, id=box.model_name, generation=box.generation)
    assert cargo.observation() == public
    measured = Measurement(.542, .391, .248, 1, True, 23.5)
    cargo.sync(box, measured)
    assert cargo.observation() == dict(public, measured=vars(measured))
    assert cargo.bodies == (box,)
    cargo.clear(box)
    assert cargo.observation() == dict(schema=2, id="", generation=box.generation+1)
    newer = cargo.spawn()
    with pytest.raises(ValueError, match="stale"):
        cargo.sync(box, measured)
    assert cargo.current == newer and "measured" not in cargo.observation()


@pytest.mark.parametrize("change", [
    dict(height_source=3), dict(height_source=0), dict(depth=float("nan")),
    dict(width=-1.), dict(height=0.), dict(stamp_sec=float("inf")),
])
def test_prior_or_invalid_measurement_rejected(change):
    with pytest.raises(ValueError):
        replace(Measurement(.55, .4, .25, 1, True, 23.5), **change)


def test_finalizing_keeps_three_independent_instances_and_forbids_a_fourth():
    cargo = Cargo(12)
    placed = []
    for _ in range(3):
        box = cargo.spawn()
        with pytest.raises(ValueError):
            cargo.attach(box)
        cargo.sync(box, Measurement(.56, .4, .25, 2, True, 3.))
        cargo.attach(box)
        with pytest.raises(ValueError):
            cargo.clear(box)
        cargo.release(box)
        with pytest.raises(ValueError):
            cargo.release(box)
        with pytest.raises(ValueError):
            cargo.clear(box)
        cargo.finalize(box)
        placed.append(box)
        assert cargo.current is None and cargo.bodies == tuple(placed)
    assert len(set(placed)) == 3
    with pytest.raises(ValueError, match="capacity"):
        cargo.spawn()
