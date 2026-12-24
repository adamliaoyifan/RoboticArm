"""Independent replay must detect corrupted typed answers and unsafe refusals."""

from copy import deepcopy
from dataclasses import fields, make_dataclass, replace

import pytest
from geometry_msgs.msg import Point
from luggage_msgs import srv
from luggage_description.container_geometry import contains_point
from luggage_perception.cargo_empty_initialization import EmptyDeclaration
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind

from occ_query_read_oracle import QueryReadOracle
from test_cargo_map_query_service import boundary, invoke, request


@pytest.fixture
def sample():
    store, _, service = boundary()
    store.mapper.mark_occupied_voxel(5, 5, 5, label=7, instance_id=31)
    store._snapshot = store._build_snapshot()
    oracle = QueryReadOracle(store.mapper, store, {}, contains_point)
    return store, service, oracle


def answer(sample, kind):
    _, service, _ = sample
    message, callback = {
        "summary": (srv.GetCargoMapSummaryV2, service.summary),
        "roi": (srv.QueryCargoCellsV2, service.cells),
        "distance": (srv.QueryCargoDistanceV2, service.distance),
        "surface": (srv.GetCargoSurfacePatchV2, service.surface),
    }[kind]
    req = request(message)
    req.query.limit = 17
    if kind == "distance":
        req.points = [Point(x=-0.06, y=-0.06, z=0.11), Point(x=0.0, y=0.0, z=0.18)]
        req.max_radius_m = 0.3
    return req, invoke(callback, message, req)


@pytest.mark.parametrize("kind", ["summary", "roi", "distance", "surface"])
def test_actual_serialized_answers_and_corrupted_identity(sample, kind):
    req, response = answer(sample, kind)
    before = sample[0].identity
    sample[2].verify(kind, req, response)
    assert sample[0].identity == before
    response.meta.identity.revision += 1
    with pytest.raises(AssertionError, match="RESPONSE_IDENTITY"):
        sample[2].verify(kind, req, response)


@pytest.mark.parametrize(
    "kind,reason",
    [
        ("summary", "unknown_count"),
        ("roi", "CELL_FACTS"),
        ("distance", "NEAREST_DISTANCE"),
        ("surface", "height"),
    ],
)
def test_changed_payload_is_rejected(sample, kind, reason):
    req, response = answer(sample, kind)
    if kind == "summary":
        response.unknown_count += 1
    elif kind == "roi":
        response.cells[0].state = 2
    elif kind == "distance":
        response.results[0].occupied.distance_m += 0.01
    else:
        response.height[0] += 0.01
    with pytest.raises(AssertionError, match=reason):
        sample[2].verify(kind, req, response)


def test_budget_refusal_requires_no_false_clearance_certificate(sample):
    req, response = answer(sample, "distance")
    response.meta.status = "QUERY_BUDGET_EXHAUSTED"
    response.meta.complete = False
    point = response.results[0]
    point.status = point.occupied.status = "QUERY_BUDGET_EXHAUSTED"
    point.occupied.exact = point.occupied.has_cell = point.occupied.has_distance = False
    point.occupied.lower_bound_m = 0.0
    sample[2].verify("distance", req, response)
    unsafe = deepcopy(response)
    unsafe.results[0].occupied.exact = True
    with pytest.raises(AssertionError, match="BUDGET_CERTIFICATION"):
        sample[2].verify("distance", req, unsafe)
    point.occupied.lower_bound_m = 0.2
    with pytest.raises(AssertionError, match="BUDGET_LOWER_BOUND_TRUTH"):
        sample[2].verify("distance", req, response)


def test_legacy_admission_refusal_is_not_a_successful_volume(sample):
    store, _, oracle = sample
    req = srv.GetCargoVolumeV2.Request()
    req.scene_revision = "scene"
    req.geometry_hash = store.mapper.geometry_hash
    req.expected_epoch = store.identity.epoch
    req.expected_content_digest = store.identity.content_digest
    req.expected_map_revision = store.identity.revision
    response = srv.GetCargoVolumeV2.Response()
    response.reason = "NO_CONFIRMED_MEASURED_VOLUME"
    oracle.verify_legacy("roi", req, response, {"scene_revision": "scene"})
    response.states = [2]
    with pytest.raises(AssertionError, match="LEGACY_REFUSAL_DATA"):
        oracle.verify_legacy("roi", req, response, {"scene_revision": "scene"})
    response.states = []
    req.expected_map_revision += 1
    with pytest.raises(AssertionError, match="LEGACY_REFUSAL"):
        oracle.verify_legacy("roi", req, response, {"scene_revision": "scene"})
    response.reason = "SNAPSHOT_IDENTITY_MISMATCH"
    oracle.verify_legacy("roi", req, response, {"scene_revision": "scene"})


def test_voxel_hash_cannot_be_replaced_by_an_unrelated_nonempty_digest(sample):
    req, response = answer(sample, "summary")
    response.meta.identity.voxel_digest = "a" * 64
    with pytest.raises(AssertionError, match="VOXEL_DIGEST"):
        sample[2].verify("summary", req, response)


@pytest.mark.parametrize("field", ["logodds", "locked", "shadow", "shadow_label"])
def test_private_primary_fact_is_bound_by_independent_hash(sample, field):
    req, response = answer(sample, "summary")
    mapper = sample[0].mapper
    if field == "logodds":
        mapper._occupancy.values[0] += 0.01
    elif field == "locked":
        mapper._occupancy.geometry_locked[0] = True
    elif field == "shadow":
        mapper._sensor_values[0] += 0.01
    else:
        mapper._sensor_labels[0] = 19
    oracle = QueryReadOracle(mapper, sample[0], {}, contains_point)
    with pytest.raises(AssertionError, match="VOXEL_DIGEST"):
        oracle.verify("summary", req, response)


@pytest.mark.parametrize("field", ["initialization_id", "declared_by", "initialization_stamp_ns"])
def test_declared_empty_provenance_is_bound_by_independent_hash(monkeypatch, field):
    store, _, service = boundary()
    declaration = EmptyDeclaration(
        producer="grid_g",
        expected_epoch=store.epoch,
        config_digest=store.lifecycle.record.config_digest,
        declared_by="operator:test",
    )
    update = MapUpdate(
        "empty-test", UpdateKind.INITIALIZE_EMPTY,
        geometry_hash=store.mapper.geometry_hash, initialization=declaration,
    )
    assert store.apply_update(update).accepted
    req = request(srv.GetCargoMapSummaryV2)
    response = invoke(service.summary, srv.GetCargoMapSummaryV2, req)
    QueryReadOracle(store.mapper, store, {}, contains_point).verify("summary", req, response)

    snapshot = store.snapshot()
    assert getattr(snapshot, field)
    altered = replace(snapshot, **{field: 0 if field == "initialization_stamp_ns" else ""})
    monkeypatch.setattr(store, "snapshot", lambda: altered)
    with pytest.raises(AssertionError, match="VOXEL_DIGEST"):
        QueryReadOracle(store.mapper, store, {}, contains_point).verify("summary", req, response)


def snapshot_without(snapshot, *omitted):
    names = [f.name for f in fields(snapshot) if f.name not in omitted]
    frozen = make_dataclass("FrozenSnapshot", names, frozen=True)
    return frozen(*(getattr(snapshot, name) for name in names))


def test_partial_initialization_layout_is_rejected(sample, monkeypatch):
    store, _, oracle = sample
    req, response = answer(sample, "summary")
    partial = snapshot_without(store.snapshot(), "declared_by")
    monkeypatch.setattr(store, "snapshot", lambda: partial)
    with pytest.raises(AssertionError, match="INCOMPLETE_INITIALIZATION_PROVENANCE"):
        oracle.verify("summary", req, response)


# Same sample produced by 51363c98fcee (schema 1) and 32c071fa490f (pre-declaration schema 2).
@pytest.mark.parametrize(
    "schema,digest",
    [
        (1, "3d45fc94929717b7e5dc03604c993d5b0c798e41ecfd73424451e2e307c65caf"),
        (2, "5839967fabc6459d280c20408d964122228022308432b1dd5edeae2a1a31bf88"),
    ],
    ids=["schema-1", "schema-2"],
)
def test_frozen_replay_rejects_digest_substitution(sample, monkeypatch, schema, digest):
    store, _, current = sample
    req, response = answer(sample, "summary")
    identity = response.meta.identity
    current_digest = identity.voxel_digest
    identity.index_schema_version = schema
    identity.voxel_digest = digest
    reason = "UNSUPPORTED_INDEX_SCHEMA" if schema == 1 else "VOXEL_DIGEST"
    with pytest.raises(AssertionError, match=reason):
        current.verify("summary", req, response)

    frozen = snapshot_without(
        store.snapshot(), "initialization_id", "declared_by", "initialization_stamp_ns"
    )
    monkeypatch.setattr(store, "snapshot", lambda: frozen)
    replay = QueryReadOracle(store.mapper, store, {}, contains_point)
    replay.verify("summary", req, response)
    identity.voxel_digest = current_digest
    with pytest.raises(AssertionError, match="VOXEL_DIGEST"):
        replay.verify("summary", req, response)


def test_named_overlap_geometry_and_binding_are_in_the_hash(sample):
    store, service, _ = sample
    geometry = {}
    for name, x in [("first", -0.04), ("second", 0.04)]:
        box = ((x, 0.0, 0.08), (0.12, 0.12, 0.12), 0.0)
        assert store.apply_update(
            MapUpdate(operation_id=name, kind=UpdateKind.ADD_BOX_V1, box=box, box_id=name)
        ).accepted
        geometry[name] = frozenset(store.mapper._iter_placed_box_voxels(*box))
    oracle = QueryReadOracle(store.mapper, store, geometry, contains_point)
    req = request(srv.GetCargoMapSummaryV2)
    response = invoke(service.summary, srv.GetCargoMapSummaryV2, req)
    oracle.verify("summary", req, response)
    renamed = {"wrong-name": geometry["first"], "second": geometry["second"]}
    with pytest.raises(AssertionError, match="VOXEL_DIGEST"):
        QueryReadOracle(store.mapper, store, renamed, contains_point).verify(
            "summary", req, response
        )
