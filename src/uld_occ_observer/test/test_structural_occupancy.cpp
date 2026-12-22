#include "uld_occ_observer/observer.hpp"
#include "uld_occ_observer/freespace_query.hpp"
#include <iostream>

using namespace uld_occ_observer;
int main() {
  int failures = 0;
  auto check = [&](bool ok, const char* name) {
    if (!ok) { std::cerr << "FAIL " << name << '\n'; ++failures; }
  };
  GeometryDescriptor geometry{"geometry", "artifact", 1., 1., 0., 1., {}};
  StructuralOccupancy structure{std::string(64, 'a'), "synthetic-container", {{4,4,4}}};
  ObservationStore store(geometry, .1, {}, "ros", "configuration-with-structure", false, structure);
  store.initialize_empty(1, "empty", "fixture-authority", 100);
  const auto before = store.snapshot();
  auto cell = before->cell({4,4,4});
  check(cell.known && cell.value.occupied && cell.value.structural && !cell.value.declared_free,
        "declaration cannot erase structure");
  check(before->identity().observed_revision == 0, "structure gives no sensor revision");
  const auto surface = before->surface();
  check(!surface->at(44).has_occupied && surface->at(44).top_z == 0.,
        "structure not a cargo support face");
  FreespaceRequest request;
  request.box_length_m = request.box_width_m = request.box_height_m = .1;
  request.yaw_mode = 0;
  request.limit = 4096;
  const auto placements = query_freespace(*before, request);
  check(!placements.candidates.empty(), "structure does not force universal refusal");
  for (const auto& candidate : placements.candidates)
    check(candidate.cell_z == 0, "structure cannot become elevated query support");
  OpticalObservation observation;
  observation.identity = {"lidar", "cross-rib", "lidar", "ros", "geometry", 2, 200};
  observation.lidar_xyz = true;
  observation.uld_from_optical.translation = {-.45, -.05, .45};
  observation.uld_from_optical.stamp_ns = 200;
  observation.points_m = {{.9, 0., 0.}};
  auto receipt = store.integrate(observation);
  check(receipt.status == "INTEGRATED" && receipt.free_keys > 0, "actual miss integration");
  cell = store.snapshot()->cell({4,4,4});
  check(cell.value.occupied && cell.value.structural, "sensor miss cannot erase structure");
  check(store.snapshot()->surface()->at(44).sensor_known_count == 0,
        "a structural voxel crossed by a ray is not sensor coverage");
  observation.identity.stamp_ns = 210;
  observation.identity.observation_id = "hit-above";
  observation.uld_from_optical.stamp_ns = 210;
  observation.points_m = {{.4, 0., .2}};
  receipt = store.integrate(observation);
  const auto after = store.snapshot();
  const auto& column = after->surface()->at(44);
  check(receipt.status == "INTEGRATED" && after->cell({4,4,6}).value.occupied &&
        !after->cell({4,4,6}).value.structural && after->cell({4,4,4}).value.structural,
        "sensor obstacle survives above the immutable structure");
  check(column.sensor_known_count == 1 && column.has_occupied &&
        std::abs(column.top_z - .7) < 1e-9, "only the actual measured top can support");
  const auto checkpoint = store.checkpoint();
  ObservationStore restored(geometry, .1, {}, "ros", "configuration-with-structure", false, structure);
  restored.restore(checkpoint, 1);
  check(restored.snapshot()->cell({4,4,4}).value.structural, "structure survives checkpoint restore");
  store.reset(2);
  // A reset does not count structure as an integrated frame or renew empty authority.
  try { store.snapshot(); check(false, "reset readiness"); } catch (const Error&) {}
  observation.identity.epoch = 3; observation.identity.stamp_ns = 300;
  observation.uld_from_optical.stamp_ns = 300;
  store.integrate(observation);
  check(store.snapshot()->cell({4,4,4}).value.structural, "structure survives epoch reset");
  auto empty = structure;
  empty.cells.clear();
  try {
    ObservationStore bad(geometry, .1, {}, "ros", "configuration", false, empty);
    check(false, "empty configured projection refused");
  } catch (const Error&) {}
  auto invalid = structure;
  invalid.cells.push_back({-1, 0, 0});
  try {
    ObservationStore bad(geometry, .1, {}, "ros", "configuration", false, invalid);
    check(false, "inactive structure refused");
  } catch (const Error&) {}
  std::cout << "structural-occupancy failures=" << failures << '\n';
  return failures ? 1 : 0;
}
