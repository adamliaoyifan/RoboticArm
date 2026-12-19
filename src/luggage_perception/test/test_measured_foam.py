"""Measured full-face preview. No ROS or site-specific pickup coordinates."""
import itertools
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_perception.dynamic_top_surface import DynamicTopConfig, estimate_dynamic_top_surface
from luggage_perception.eval.dynamic_suction_renderer import (
    NadirRenderer, make_b1_case, make_b2_case, make_b4_case)
from luggage_perception.instance_depth_component import isolate_depth_component
from luggage_perception.measured_foam import measured_steps, supported_centers
from luggage_perception.suction_footprint_containment import check_footprint_containment
from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator
from test_suction_patch_evaluator import INTR, make_model

SEEDS = (11, 23, 47, 83, 101)


class CompleteView(NadirRenderer):
    def render_planes(self, planes, **kwargs):
        kwargs.update(missing_frac=0., outlier_frac=0.)
        return super().render_planes(planes, **kwargs)


def foam():
    model = make_model(.18, max_normal_tilt_deg=20.,
                       max_normal_deviation_p95_deg=15., min_connected_plane_fraction=.70)
    model.max_peak_to_valley_m = None
    model.identity_hash = "synthetic-foam"
    model.measured_foam = True
    return model


def evaluate(case, region=None):
    x0, y0, x1, y1 = case.bbox
    if region is None:
        region = np.zeros(case.depth_mm.shape, bool)
        region[y0:y1, x0:x1] = True
    comp = isolate_depth_component(case.depth_mm, mask=region)
    if not comp.ok:
        return None
    top = estimate_dynamic_top_surface(case.depth_mm, comp.mask, INTR, case.mat4,
        stamp=case.stamp, frame=case.frame, instance_region=region,
        config=DynamicTopConfig(normal_tol_deg=20.))
    ev = SuctionPatchEvaluator(foam())
    ev.update(case.depth_mm, INTR, case.mat4, top, instance_region=region,
              stamp=case.stamp, frame_id=case.frame, instance_id=case.instance_id,
              generation=case.generation, capture_observed_domain=True)
    return ev


def contained(domain, uv, yaw):
    return check_footprint_containment(domain.valid_cells, origin_uv=domain.origin_uv,
        cell_size_m=domain.cell_size_m, center_uv=uv, yaw_rad=yaw,
        footprint_size_xy_m=(.18, .18), boundary_margin_m=.015).contained


@pytest.mark.parametrize('tilt,yaw,noise,seed', tuple(itertools.product(
    (0, 5), (0, 30), (0, 2), SEEDS)))
def test_fully_observed_face(tilt, yaw, noise, seed):
    case, _ = make_b1_case(CompleteView(), tilt, yaw, noise, seed, 1.)
    result = evaluate(case).copy_output()
    assert result.accepted
    d = result.observed_top_domain
    for pick in result.accepted:
        assert contained(d, pick.center_uv, 0.)
        a = np.deg2rad(yaw)
        rotation = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        corners = np.array(list(itertools.product((-.09, .09), repeat=2)))
        world_xy = corners @ np.array([d.u_axis_world, d.v_axis_world])[:, :2] + pick.center_world[:2]
        assert (abs((world_xy-case.gt_center_xy) @ rotation) <= np.array(case.gt_size_wh)/2).all()


@pytest.mark.parametrize('height,angle,seed', tuple(itertools.product((6, 20), (0, 45), SEEDS)))
def test_forced_crossing(height, angle, seed):
    case, _ = make_b2_case(CompleteView(), height, angle, 0, seed, 1.)
    ev = evaluate(case)
    assert ev is not None
    result = ev.copy_output()
    d = result.observed_top_domain
    assert d is not None
    mid = np.array([*case.gt_center_xy, case.gt_top_z])
    uv = np.array([d.u_axis_world, d.v_axis_world]) @ mid
    direction = np.deg2rad(angle)
    normal = np.array([-np.sin(direction), np.cos(direction)])
    for pick in result.accepted:
        projected = np.array([d.u_axis_world, d.v_axis_world])[:, :2] @ normal
        assert abs((np.array(pick.center_world[:2])-mid[:2]) @ normal) >= .09 * abs(projected).sum()
    # The forced request must actually reach the public directed interface,
    # even if the measured domain alone already excludes this centre.
    position = SimpleNamespace(x=mid[0], y=mid[1], z=mid[2]-.125)
    rotation = SimpleNamespace(x=0., y=0., z=0., w=1.)
    header = SimpleNamespace(frame_id='world', stamp=SimpleNamespace(sec=1, nanosec=0))
    detection = SimpleNamespace(
        id=case.instance_id, header=header, top_surface_valid=True, height_valid=True,
        height_source=1, HEIGHT_SOURCE_MEASURED_SUPPORT=1, width=case.gt_size_wh[0],
        depth=case.gt_size_wh[1], height=.25,
        pose=SimpleNamespace(position=position, orientation=rotation))
    context = ev.directed_quality_context(detection)
    query = context.evaluate(uv, 0., deadline=1., max_refinements=4, clock=lambda: 0.)
    assert not query.accepted
    assert query.reason.startswith(('SUCTION_REJECT_', 'FOOTPRINT_'))


@pytest.mark.parametrize('kind,seed', tuple(itertools.product(
    ('ridge','fold','seam','sparse','checkerboard','too_small'), SEEDS)))
def test_unsealable(kind, seed):
    ev = evaluate(make_b4_case(NadirRenderer(), kind, seed, 1.))
    assert ev is None or not ev.copy_output().accepted


@pytest.mark.parametrize('defect,yaw', tuple(itertools.product(
    ('missing','mask','arm','edge'), (0., np.pi/6))))
def test_reject_defect_and_restore_same_pose(defect, yaw):
    case, _ = make_b1_case(CompleteView(), 0, 0, 0, 11, 1.)
    x0,y0,x1,y1 = case.bbox
    mask = np.zeros_like(case.depth_mm, dtype=bool)
    mask[y0:y1,x0:x1] = True
    d = evaluate(case, mask).copy_output().observed_top_domain
    mid = np.array([*case.gt_center_xy, case.gt_top_z])
    uv = np.array([d.u_axis_world, d.v_axis_world]) @ mid
    assert contained(d, uv, yaw)
    x, y = int(INTR.cx), int(INTR.cy)
    if defect == 'missing':
        case.depth_mm[y,x] = 0
    elif defect == 'mask':
        mask[y,x] = False
    elif defect == 'arm':
        mask[y-3:y+4,x0:x+2] = False
    else:
        mask[:,x+15:] = False
    ev = evaluate(case, mask)
    if ev is not None and ev.copy_output().observed_top_domain is not None:
        d = ev.copy_output().observed_top_domain
        uv = np.array([d.u_axis_world, d.v_axis_world]) @ mid
        assert not contained(d, uv, yaw)


@pytest.mark.parametrize('width', (1, 2, 80))
@pytest.mark.parametrize('noise', (0., .0008, .0015))
def test_raw_oblique_groove_or_step(width, noise):
    x, y = np.mgrid[-18:19, -18:19]
    angle = np.deg2rad(np.arange(0, 91, 5))[:, None, None]
    d = np.cos(angle)*x + np.sin(angle)*y
    surface = -.006 * (abs(d-width/2+.1) < width/2)
    surface += np.random.default_rng(11).normal(0, noise, d.shape)
    _, violations = measured_steps(surface, np.ones_like(surface, bool), .005, .010, .004)
    assert violations.all()


def test_search_mask_matches_whole_cell_oracle_including_edges_and_holes():
    cells = np.ones((93, 71), bool)
    cells[27, 35] = False
    domain = SimpleNamespace(valid_cells=cells, origin_uv=(-.2, -.1), cell_size_m=.005)
    rng = np.random.default_rng(42)
    indices = rng.integers([0, 0], cells.shape, size=(128, 2))
    expected = [contained(domain, domain.origin_uv+(ij+.5)*.005, 0.) for ij in indices]
    assert any(expected) and not all(expected)
    np.testing.assert_array_equal(supported_centers(domain, foam(), *indices.T), expected)


def test_measured_recovery_does_not_relabel_unknown_or_competing_surface():
    from luggage_perception.measured_foam import measured_top
    case, _ = make_b1_case(CompleteView(), 0, 0, 0, 11, 1.)
    mask = np.zeros_like(case.depth_mm, dtype=bool)
    x0, y0, x1, y1 = case.bbox
    mask[y0:y1, x0:x1] = True
    comp = isolate_depth_component(case.depth_mm, mask=mask)
    y, x = int(INTR.cy), int(INTR.cx)
    comp.mask[y, x:x+4] = False
    top = estimate_dynamic_top_surface(case.depth_mm, comp.mask, INTR, case.mat4,
        stamp=case.stamp, frame=case.frame, instance_region=mask)
    case.depth_mm[y, x+1] = 0
    top.plane_labels[y, x+2] = top.winner_plane_id + 1
    case.depth_mm[y, x+3] += 20
    raw = case.depth_mm.copy()
    recovered = measured_top(top, case.depth_mm, mask, INTR, case.mat4, foam())
    np.testing.assert_array_equal(case.depth_mm, raw)
    assert not top.winning_patch_mask[y, x]
    assert recovered.winning_patch_mask[y, x]
    assert not recovered.winning_patch_mask[y, x+1:x+4].any()
    assert recovered.plane_labels[y, x+2] == top.winner_plane_id+1


def test_smooth_gradient_and_true_step_at_same_height_span():
    h = np.zeros((3, 37, 37))
    h[0] = np.arange(37) * .0009
    h[1, 18:] = .004
    h[2, 18:] = .0041
    _, count = measured_steps(h, np.ones_like(h, bool), .005, .010, .004)
    assert count[0] == count[1] == 0
    assert count[2] > 0


def test_effective_policy_and_replay_are_distinct_from_file_identity():
    from luggage_description.suction_contact_model import ContactModel
    m = foam()
    saved = m.as_dict()
    m.measured_foam = False
    assert m.identity_hash == saved['identity_hash']
    assert 'measured_foam' not in m.as_dict()
    assert ContactModel(**saved).measured_foam
    assert not ContactModel(**m.as_dict()).measured_foam
