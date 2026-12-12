"""Compare the obstacle filter with a complete, ordered SAT traversal."""

import numpy as np
import pytest

from packing_newton.arm.collision import CollisionScene


class Exhaustive(CollisionScene):
    def _candidates(self, bound, phase):
        yield from self.obstacles
        if phase in self.static_payload:
            yield "payload", self.static_payload[phase]


def pose(position, rotation=None):
    tf = np.eye(4)
    tf[:3, 3] = position
    if rotation is not None:
        tf[:3, :3] = rotation
    return tf


def scene(obstacles):
    return dict(obstacles=obstacles, allowed_contacts=[],
                link_bounds=[dict(link="link", link_from_box=np.eye(4), size=[.1, .12, .08])],
                tool_from_payload=np.eye(4), payload_size=[.18, .1, .1],
                base_from_pick_box=pose([2, 0, 0]), base_from_settled_box=pose([-2, 0, 0]))


@pytest.mark.parametrize("phase", ["pick", "carry", "retreat"])
def test_ordered_gap_and_contact(phase):
    rng = np.random.default_rng(451)
    def rotation():
        q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        return q
    obstacles = [dict(name=str(i), base_from_box=pose(rng.uniform(-1, 1, 3), rotation()),
                      size=rng.uniform(.001, .31, 3)) for i in range(80)]
    case = scene(obstacles)
    case["allowed_contacts"] = [[phase, "link", "0"]]
    actual, expected = CollisionScene(case), Exhaustive(case)
    for x in [4, 3, 2, 1, .8, .5, .1, 0, -.3, -2]:
        poses = dict(link=pose([x, 0, 0], rotation()),
                     suction_contact_frame=pose([x, .2, .1], rotation()))
        assert actual.inspect(poses, phase) == expected.inspect(poses, phase)
        assert actual.minimum_gap == expected.minimum_gap


@pytest.mark.parametrize("delta", [0., 1e-12, -1e-12])
def test_omits_distant_boxes_but_keeps_touching_and_unapproved_pairs(delta):
    obstacles = [dict(name=name, base_from_box=pose([x, 0, 0]), size=[.1]*3)
                 for name, x in (("far", 8.), ("allowed", 0.), ("first", .1+delta), ("last", 0.))]
    case = scene(obstacles)
    case["allowed_contacts"] = [["pick", "link", "allowed"]]
    actual, expected = CollisionScene(case), Exhaustive(case)
    poses = dict(link=np.eye(4))
    actual.minimum_gap = expected.minimum_gap = .02
    assert [name for name, _ in actual._candidates(actual.links[0][1], "pick")] == [
        "allowed", "first", "last", "payload"]
    found = actual.inspect(poses, "pick")
    assert found == expected.inspect(poses, "pick")
    assert found["obstacle"] == ("last" if delta > 0 else "first")
    assert actual.minimum_gap == expected.minimum_gap
