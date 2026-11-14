"""Quarter-turn admission on observed floor and solid support, at one grid."""
import math

import pytest

from luggage_packing.placement_query import placement_query
from luggage_packing.placement_volume_query import KnownFreeVolume
from test_placement_query import observed_map


@pytest.mark.parametrize("mode", ["floor", "stack"])
@pytest.mark.parametrize("heading", range(4))
def test_directed_heading_has_matching_surface_and_volume_support(mode, heading):
    surface, volume = observed_map(resolution=.02)
    support_height = .2 if mode == "stack" else 0.
    if mode == "stack":
        # The observed solid platform occupies exactly the lower ten grid layers.
        # Surface heights are floor-relative; volume.floor_z is container-absolute.
        surface["state"] = [["occupied"] * surface["nx"]
                            for _ in range(surface["ny"])]
        surface["height"] = [[support_height] * surface["nx"]
                             for _ in range(surface["ny"])]
        support_layers = round(support_height / volume["resolution"])
        layer_cells = volume["nx"] * volume["ny"]
        volume["states"][:support_layers * layer_cells] = [2] * (
            support_layers * layer_cells)

    yaw = heading * math.pi / 2
    result = placement_query(surface, (.12, .08, .1), allowed_yaws=(yaw,),
                             volume_verifier=KnownFreeVolume(volume))
    feasible = [row for row in result["candidates"] if row["feasible"]]
    assert result["success"] and feasible
    for row in feasible:
        assert math.remainder(row["heading_theta"] - yaw, math.tau) == pytest.approx(0.)
        assert row["center_container"][2] == pytest.approx(
            volume["floor_z"] + support_height + .05)
        assert row["support_score"] == pytest.approx(1.)
        assert row["volume_verified"]
