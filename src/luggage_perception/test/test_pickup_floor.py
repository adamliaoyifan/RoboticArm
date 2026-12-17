"""The measured floor belongs to the pickup station, never to a box or ULD."""

from dataclasses import replace

import numpy as np
import pytest

from luggage_perception.pickup_floor import PickupFloorSession
from luggage_perception.top_support_estimator import (
    TopSupportConfig, TopSurfaceEstimate, compose_box_geometry,
)


def acquisition():
    # A dense lid dominates the scene. Only the sparse, inclined ring is floor.
    top = TopSurfaceEstimate(np.array([0., 0.]), .21, 0., .5, .35, 1.)
    x, y = np.mgrid[-.44:.44:.015, -.37:.37:.015].reshape(2, -1)
    floor = np.column_stack([x, y, .02 * x + .01 * y])
    x, y = np.mgrid[-.25:.25:.004, -.175:.175:.004].reshape(2, -1)
    lid = np.column_stack([x, y, np.full(len(x), .21)])
    return floor, lid, top


def measure(session, points, top, **kwargs):
    options = dict(stamp_ns=100, identity="sensor:profile:base:station", config=TopSupportConfig())
    options.update(kwargs)
    return session.support(points, top, **options)


def test_dominant_lid_and_masked_clutter_do_not_replace_station_floor():
    floor, lid, top = acquisition()
    clutter = floor - [0, 0, .08]
    cloud = np.vstack((floor, lid, clutter))
    mask = np.arange(len(cloud)) >= len(floor) + len(lid)
    session = PickupFloorSession()
    transform = np.array([[0., -1., 0., 2.], [1., 0., 0., 1.],
                          [0., 0., 1., 3.], [0., 0., 0., 1.]])
    support = measure(session, cloud, top, excluded=mask, base_from_station=transform)
    assert support.support_z == pytest.approx(0, abs=1e-6)
    ref = session.reference
    assert [2., 1., 3.] @ np.asarray(ref.normal_base) == pytest.approx(ref.offset_m)
    assert ref.stamp_ns == 100 and len(ref.sha256) == 64
    assert ref.identity == "sensor:profile:base:station"


def test_changed_box_reuses_measured_plane_at_new_center_and_updates_height():
    floor, _, top = acquisition()
    session = PickupFloorSession()
    box1 = compose_box_geometry(top, measure(session, floor, top))
    original = session.reference
    top2 = replace(top, center_xy=np.array([.1, 0.]), width=.42, top_z=.262)
    box2 = compose_box_geometry(top2, measure(session, floor, top2, stamp_ns=200))
    assert box2.width != box1.width
    assert box2.height - box1.height == pytest.approx(.05, abs=1e-6)
    assert session.reference == original
    assert session.fit_count == session.issue_count == 1
    assert box2.support.stamp > box1.support.stamp


def test_no_floor_occlusion_and_separated_regions_do_not_issue():
    floor, lid, top = acquisition()
    session = PickupFloorSession()
    for cloud in (lid, floor[:0], floor[floor[:, 0] > .28],
                  floor[abs(floor[:, 0]) > .28]):
        with pytest.raises(ValueError, match="PICKUP_FLOOR_"):
            measure(session, cloud, top)
        assert session.reference is None and session.issue_count == 0
    with pytest.raises(ValueError, match="UNOBSERVABLE"):
        measure(session, floor, top, excluded=np.ones(len(floor), bool))
    assert session.issue_count == 0


@pytest.mark.parametrize("change", ["device", "base", "config", "conflict"])
def test_identity_or_measured_conflict_invalidates_before_reuse(change):
    floor, _, top = acquisition()
    session = PickupFloorSession()
    measure(session, floor, top)
    options = {}
    if change == "device":
        options["identity"] = "new_profile"
    elif change == "base":
        transform = np.eye(4)
        transform[0, 3] = .1
        options["base_from_station"] = transform
    elif change == "config":
        options["config"] = TopSupportConfig(support_outer_margin=.20)
    else:
        floor[:, 2] -= .03
    with pytest.raises(ValueError, match="CONFLICT" if change == "conflict" else "IDENTITY_CHANGED"):
        measure(session, floor, top, stamp_ns=200, **options)
    assert session.reference is None and session.issue_count == 1


def test_restart_and_explicit_station_reset_require_fresh_measurement():
    floor, lid, top = acquisition()
    session = PickupFloorSession()
    measure(session, floor, top)
    session.invalidate()
    for empty in (session, PickupFloorSession()):
        with pytest.raises(ValueError, match="UNOBSERVABLE"):
            measure(empty, lid, top)
        assert empty.reference is None
        measure(empty, floor, top, stamp_ns=300)
        assert empty.reference.stamp_ns == 300


def test_tilt_and_invalid_transform_reject():
    floor, _, top = acquisition()
    session = PickupFloorSession()
    with pytest.raises(ValueError, match="INVALID_TRANSFORM"):
        measure(session, floor, top, base_from_station=np.zeros((4, 4)))
    floor[:, 2] = .12 * floor[:, 0]
    with pytest.raises(ValueError, match="TILT"):
        measure(session, floor, top)
    assert session.issue_count == 0
