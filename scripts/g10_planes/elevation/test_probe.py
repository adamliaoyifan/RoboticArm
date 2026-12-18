import math

import numpy as np
import pytest

from probe import SHAPE_YX, cell_metrics, footprint_weights, windows


def test_partial_edges_in_yx_order():
    weights = footprint_weights((-.730, -.972), (.020, .010))
    np.testing.assert_allclose(weights[:2, :3], [[.05, .10, .05], [.2, .4, .2]])
    assert weights.sum() == pytest.approx(1.0)


def test_full_area_denominator_and_occupancy():
    valid = np.zeros(SHAPE_YX, bool)
    valid[0, :3] = True
    conflict = np.zeros_like(valid)
    conflict[0, 3] = True
    free, above = np.zeros_like(valid), np.zeros_like(valid)
    free[0, 1] = above[0, 2] = True
    metrics = cell_metrics(dict(origin_xy_m=[-.745, -.985], resolution_m=.01,
                                valid=valid, conflict=conflict, occ_free=free, occ_above=above, occ_at=np.where(valid,2,255),
                                mu_mm=np.where(valid, 760., np.nan),
                                sigma_mm=np.where(valid, 5., np.nan)))
    weights = footprint_weights((-.720, -.980), (.050, .010))
    result = {key: np.sum(weights * a) for key, a in metrics.items()}
    assert result["valid_fraction"] == pytest.approx(.6)
    for key in ("conflict_fraction", "valid_occ_free_fraction", "valid_occ_above_fraction"):
        assert result[key] == pytest.approx(.2)
    one_sigma = math.erf(1 / math.sqrt(2))
    assert result["mass_760"] == pytest.approx(.6 * one_sigma)
    assert result["conservative_mass_760"] == pytest.approx(.2 * one_sigma)
    assert result["mass_755"] > result["mass_770"] > 0


@pytest.mark.parametrize("center", [(-.744, -.5), (-.1, -.5), (-.5, -.29), (-.5, -.98)])
def test_reject_clipping(center):
    with pytest.raises(ValueError, match="out-of-bounds"):
        footprint_weights(center, (.02, .02))


def test_pairing_includes_box_and_checks_geometry():
    rows = []
    for box, count in (("A", 50), ("B", 162)):
        for key in range(count):
            for angle in (270, 90):
                yaw = math.radians(angle)
                rows.append(dict(name="D47", box=box, key=str(key), angle=angle,
                                 heading_container_rad=yaw, grid_origin_xy_container=[-.745, -.985],
                                 quaternion_xyzw_container=[0, 0, math.sin(yaw/2), math.cos(yaw/2)],
                                 resolution_m=.01, center_container=[-.735, -.980, 1.4],
                                 nominal_dimensions_wdh=[.01, .02, .2], footprint_area_m2=.0002,
                                 bottom_z_floor_relative_container_m=.77))
    first, weights = next(windows(rows))
    assert first["box"] == "A"
    np.testing.assert_allclose(weights[0, :2], [.5, .5])
    rows[0]["center_container"][0] += .01
    with pytest.raises(ValueError, match="mismatched"):
        next(windows(rows))
