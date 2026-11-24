"""The surface boundary preserves declared-free evidence without upgrading it."""
from copy import deepcopy

import pytest

from luggage_description.frame_contracts import ContractError, VERSION, validate_surface


def surface():
    return dict(contract_version=VERSION, kind="surface", frame_id="container_link",
                request_id="surface-test", scene_revision="scene", length_unit="m",
                stamp_ns=10, time_basis="scene", geometry_hash="geometry", map_revision=1,
                height_datum="container_origin", origin_xy_container=[0., 0.],
                resolution_m=.02, floor_z_container=.53, ceiling_z_container=2.01,
                surface_z_container=[[.53]], state=[["free"]], confidence=[["initial_empty"]])


def validate(record):
    validate_surface(record, "scene", "geometry", 1)


def test_declared_free_preserves_absolute_floor_and_distinct_provenance():
    record = surface()
    before = deepcopy(record)
    validate(record)
    assert record == before


@pytest.mark.parametrize("state,top,source,code", [
    ("occupied", .55, "initial_empty", "UNVERIFIED_SURFACE"),
    ("free", .55, "initial_empty", "SURFACE_HEIGHT_OUT_OF_RANGE"),
    ("unknown", None, "initial_empty", "UNKNOWN_SURFACE_HAS_VALUE"),
    ("unknown", .53, "unknown", "UNKNOWN_SURFACE_HAS_VALUE"),
    ("free", .53, "planned", "UNVERIFIED_SURFACE"),
    ("free", float("nan"), "initial_empty", "INVALID_NUMERIC_PAYLOAD"),
])
def test_prior_cannot_become_measured_support_or_unknown_free(state, top, source, code):
    record = surface()
    record.update(state=[[state]], surface_z_container=[[top]], confidence=[[source]])
    with pytest.raises(ContractError) as error:
        validate(record)
    assert error.value.code == code


@pytest.mark.parametrize("source", ["sensor", "verified_geometry"])
@pytest.mark.parametrize("state,top", [("free", .53), ("occupied", .55)])
def test_existing_evidence_sources_remain_valid(source, state, top):
    record = surface()
    record.update(state=[[state]], surface_z_container=[[top]], confidence=[[source]])
    validate(record)
