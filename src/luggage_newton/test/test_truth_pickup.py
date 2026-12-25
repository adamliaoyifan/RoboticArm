import time
from pathlib import Path

import numpy as np
import pytest

from luggage_newton.entity import Arrival
from luggage_newton.truth_pickup import sample, top_grid


def test_active_mesh_pose_and_whole_cell_support():
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_perception.ros_suction_domain import domain_to_message, domain_from_message
    from scipy.spatial.transform import Rotation

    config = Path(__file__).resolve().parents[2]/'luggage_description/config/suction_contact_model.yaml'
    model = load_suction_contact_model(config)
    points = np.array([[-.2,-.2,.1],[.2,-.2,.1],[.2,.2,.1],
                       [-.2,-.2,.1],[.2,.2,.1],[-.2,.2,.1],
                       [-.25,-.2,-.1],[.25,-.2,-.1],[.25,.2,-.1]])
    grid = top_grid(points, model.cell_size_m)
    arrival = Arrival('carryon_123_3', 3)
    state = dict(arrival=vars(arrival), phase='PICKUP', sim_ns=2340000000,
                 pose=[1., 2., .5, 0., 0., 0., 1.])
    world = np.eye(4)
    world[:3,:3] = Rotation.from_euler('z', 90, degrees=True).as_matrix()
    box, context = sample(state, arrival, world, grid, model)
    domain = context.domain
    assert box.id == domain.instance_id == arrival.model_name
    assert (domain.generation, domain.stamp_ns) == (3, state['sim_ns'])
    assert domain.box_xyz_world == pytest.approx((-2.,1.,.5))
    assert domain.u_axis_world == pytest.approx((0.,1.,0.))
    assert domain.box_wdh == pytest.approx((.5,.4,.2))
    assert box.top_surface_pose.position.z == pytest.approx(.6)
    assert domain_from_message(domain_to_message(domain)).digest() == domain.digest()
    assert domain.cells()[50,40] and not domain.cells()[0,40]
    for uv, valid in [((1.,2.), True), ((1.2,2.),False)]:
        result = context.evaluate(uv, 0., deadline=time.monotonic()+2., max_refinements=3)
        assert result.accepted == valid
    for changed in [dict(phase='HELD'), dict(arrival=dict(vars(arrival),generation=1))]:
        with pytest.raises(ValueError, match='INACTIVE'):
            sample(dict(state, **changed),arrival,world,grid,model)


def test_no_top_no_support():
    with pytest.raises(ValueError,match='NO_FLAT_TOP'):
        top_grid(np.array([[0.,0.,0.],[1.,0.,.5],[1.,1.,.1]]),.005)


def test_second_arrival_cannot_reuse_first_support_or_a_tipping_pose():
    from luggage_newton.truth_pickup import PickupWindow
    window = PickupWindow()
    def step(seq, generation=1, speed=0., contacts=4):
        return window.observe(dict(phase='PICKUP', seq=seq, sim_ns=seq*10**7,
            arrival=dict(generation=generation), contacts=contacts, twist=[0.]*4+[speed, 0.]))
    assert [step(i) for i in range(11)] == [False]*10+[True]
    assert not step(11, 3)
    assert not step(12, 3, -.455289, 2)
    assert not any(step(i, 3) for i in range(13,23))
    assert step(23, 3)
    assert not step(24, 3, contacts=0)
    assert not step(25, 3)
    assert not step(45, 3)


@pytest.mark.parametrize('second,reason', [
    (11, 'TRUTH_STEP_MISSING'), (21, 'TRUTH_SOURCE_MISMATCH'),
    (22, None), (23, 'TRUTH_STEP_MISSING')])
def test_ordered_replay_requires_a_distinct_settled_interval_for_each_arrival(second, reason):
    from luggage_newton.truth_pickup import settled_pickup_step

    steps = (dict(phase='PICKUP', seq=i, sim_ns=i*10**7, contacts=4, twist=[0.]*6,
                  arrival=dict(generation=1 if i <= 11 else 3)) for i in range(1, 23))
    assert settled_pickup_step(steps, 11)['arrival']['generation'] == 1
    if reason:
        with pytest.raises(ValueError, match=reason):
            settled_pickup_step(steps, second)
    else:
        assert settled_pickup_step(steps, second)['arrival']['generation'] == 3


def test_register_forwards_operation_evidence_lifetime(tmp_path):
    from types import SimpleNamespace
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_newton.truth_pickup import register

    declared = {}

    class DummyNode:
        def declare_parameter(self, name, value):
            declared[name] = value
            return SimpleNamespace(value=value)

        def create_publisher(self, *_args, **_kwargs):
            return SimpleNamespace(publish=lambda _msg: None)

        def create_service(self, *_args, **_kwargs):
            return object()

    config = Path(__file__).resolve().parents[2]/'luggage_description/config/suction_contact_model.yaml'
    points = np.array([[-.2,-.2,.1],[.2,-.2,.1],[.2,.2,.1],
                       [-.2,-.2,.1],[.2,.2,.1],[-.2,.2,.1]])
    cycle = SimpleNamespace(contact_model=load_suction_contact_model(config),
                            surface=SimpleNamespace(points=points),
                            state=None, pickup=None, scene=None)
    handler = register(DummyNode(), cycle, tmp_path, lifetime_s=2430.)
    assert declared['frozen_suction_lifetime_s'] == 2430.
    assert handler.store.lifetime_s == 2430.
