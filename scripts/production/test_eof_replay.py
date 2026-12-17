import numpy as np
import pytest

from eof_replay import BASE, END, JOINTS, JointIndex, base_fk


def model():
    xml = f"""<robot><link name="world"/>
        <joint name="mount" type="fixed"><parent link="world"/>
        <child link="{BASE}"/><origin xyz="2 3 4" rpy="0 0 1"/></joint>"""
    parent = BASE
    for name in JOINTS:
        child = END if name == JOINTS[-1] else name
        xml += f"""<joint name="{name}" type="revolute"><parent link="{parent}"/>
            <child link="{child}"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint>"""
        parent = child
    return xml + "</robot>"


def sample(t, value=0):
    return t, JOINTS[::-1], [0] * 5 + [value]


def test_named_axes_wrap_and_world_offset():
    index = JointIndex([sample(1, 3), sample(50_000_001, -3)])
    row = index.at(25_000_001)
    assert row['reason'] is None
    assert row['joints'] == pytest.approx([np.pi, 0, 0, 0, 0, 0])
    expected = np.diag([-1., -1., 1., 1.])
    expected[0, 3] = -4
    np.testing.assert_allclose(base_fk(model())(row['joints']), expected, atol=1e-12)
    assert index.at(1)['joints'][0] == 3


@pytest.mark.parametrize('samples,stamp,reason', [
    ([sample(1), sample(50_000_002)], 2, 'gap'),
    ([sample(1)], 0, 'missing_left'),
    ([sample(1)], 2, 'missing_right'),
    ([sample(1), sample(1, 1)], 1, 'conflict'),
    ([sample(1), sample(4), sample(2)], 3, 'clock_reset'),
    ([(1, JOINTS[:-1], [0]*5)], 1, 'missing_axis'),
    ([sample(1, 180)], 1, 'invalid_radians'),
    ([sample(1, float('nan'))], 1, 'invalid_radians'),
])
def test_refusal(samples, stamp, reason):
    row = JointIndex(samples).at(stamp)
    assert row['reason'] == reason
    assert row['joints'] is None


@pytest.mark.parametrize('xml', [model().replace(END, 'lost'), model().replace('elfin_joint2', 'extra')])
def test_refuse_invalid_path(xml):
    with pytest.raises(ValueError):
        base_fk(xml)


def test_unwrap_stays_continuous_until_gap():
    index = JointIndex([sample(1, 3), sample(3, -3), sample(5, -2), sample(60_000_000, -1)])
    assert index.at(3)['joints'][0] == pytest.approx(2*np.pi - 3)
    assert index.at(4)['joints'][0] == pytest.approx(2*np.pi - 2.5)
    assert index.at(60_000_000)['joints'][0] == -1
