// Static-top anti-clearing behavior: grazing LiDAR terminal bands must not
// clear the surface layer, removal still happens after real pass-through
// rays, static cells without rays are retained, unknown stays blocked, the
// corridor keeps clearing, and the file key never touches depth observations.
#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/observer.hpp"
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>

using namespace uld_occ_observer;

namespace {
int failures = 0;
void expect(bool value, const char* message) {
  if (value) return;
  std::cerr << "FAIL " << message << '\n';
  ++failures;
}

GeometryDescriptor test_geometry() {
  GeometryDescriptor g;
  g.geometry_hash = "static_top_hold_geom";
  g.artifact_digest = "static_top_hold_digest";
  g.length = 1.49;
  g.width = 1.97;
  g.floor_z = 0.53;
  g.ceiling_z = 2.117;
  return g;
}

ObservationStore make_store(double lidar_pullback) {
  // Production dual-sensor policy: ceiling-shell terminals at 2.0 m, defaults
  // otherwise. Depth rays never pull back; the lidar margin rides the key.
  return ObservationStore(test_geometry(), 0.02, DepthZConfig{0.52, 6.0}, "ros",
                          "static_top_hold_digest", false, {}, 0.0, lidar_pullback,
                          OccupancyModelConfig{}, 2.0);
}

// The store's lidar origin comes from the acquisition transform, so a shot
// from an external origin carries it in uld_from_optical translation and the
// endpoints are origin-relative optical coordinates.
OpticalObservation lidar_from(const Vec3& origin, const std::string& id, std::int64_t stamp,
                              const std::vector<Vec3>& endpoints) {
  OpticalObservation item;
  item.identity.sensor_id = "livox";
  item.identity.observation_id = id;
  item.identity.optical_frame = "livox_frame";
  item.identity.clock_domain = "ros";
  item.identity.geometry_hash = test_geometry().geometry_hash;
  item.identity.epoch = 1;
  item.identity.stamp_ns = stamp;
  item.lidar_xyz = true;
  for (const auto& endpoint : endpoints)
    item.points_m.push_back({endpoint.x - origin.x, endpoint.y - origin.y, endpoint.z - origin.z});
  item.uld_from_optical.stamp_ns = stamp;
  item.uld_from_optical.translation = origin;
  return item;
}

double grazing_run() {
  // Horizontal run that climbs 0.176 m at a 15-degree grazing angle.
  return 0.176 / std::tan(15.0 * M_PI / 180.0);
}

Vec3 grazing_endpoint(double start_x) {
  return Vec3{start_x + grazing_run(), -0.005, 2.076};
}

OpticalObservation depth_shot(const std::string& id, std::int64_t stamp,
                              const std::vector<Vec3>& endpoints_optical) {
  OpticalObservation item;
  item.identity.sensor_id = "d555";
  item.identity.observation_id = id;
  item.identity.optical_frame = "camera_depth_optical_frame";
  item.identity.clock_domain = "ros";
  item.identity.geometry_hash = test_geometry().geometry_hash;
  item.identity.epoch = 1;
  item.identity.stamp_ns = stamp;
  item.lidar_xyz = false;
  item.points_m = endpoints_optical;
  item.uld_from_optical.stamp_ns = stamp;
  return item;
}

enum class State { Unknown, Free, Occupied, Inactive };
State state_of(const Snapshot& snapshot, const CellIndex& index) {
  const auto cell = snapshot.cell(index);
  if (!cell.active) return State::Inactive;
  if (!cell.known) return State::Unknown;
  return cell.value.occupied ? State::Occupied : State::Free;
}

std::set<CellIndex> occupied_cells(const Snapshot& snapshot) {
  std::set<CellIndex> out;
  snapshot.for_each_known_cell([&](const CellIndex& index, const CellValue& value) {
    if (value.occupied) out.insert(index);
  });
  return out;
}

CellIndex cell_at(double x, double y, double z) {
  // Domain origin is (-0.745, -0.985, 0.53) at 0.02 m resolution.
  auto round_index = [](double local) {
    return static_cast<int>(std::floor(local / 0.02 + 1e-9));
  };
  return {round_index(x + 0.745), round_index(y + 0.985), round_index(z - 0.53)};
}

double cell_distance(const CellIndex& index, const Vec3& point) {
  const UldDomain domain(test_geometry(), 0.02);
  const auto c = domain.center(index);
  const double dx = c.x - point.x, dy = c.y - point.y, dz = c.z - point.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void test_grazing_terminal_band_held() {
  // 15-degree grazing to the horizontal underside at z=2.076: the ray's
  // layer-crossing band is its terminal ~0.08 m. With the margin the band
  // stays as-is (unknown here); without it the same rays clear the layer.
  const Vec3 origin{-1.2, -0.005, 1.9};
  const std::vector<Vec3> endpoints{grazing_endpoint(-0.745 + 0.06),
                                    grazing_endpoint(-0.745 + 0.30),
                                    grazing_endpoint(-0.745 + 0.54)};
  auto held = make_store(0.08);
  auto cleared = make_store(0.0);
  std::int64_t stamp = 1000000000;
  for (std::size_t i = 0; i < endpoints.size(); ++i, stamp += 20000000) {
    held.integrate(lidar_from(origin, "graze" + std::to_string(i), stamp, {endpoints[i]}));
    cleared.integrate(lidar_from(origin, "graze" + std::to_string(i), stamp, {endpoints[i]}));
  }
  const auto held_snapshot = held.snapshot(stamp);
  const auto cleared_snapshot = cleared.snapshot(stamp);
  const UldDomain domain(test_geometry(), 0.02);
  const Vec3& last = endpoints.back();
  std::size_t held_band_unknown = 0, held_band_cells = 0, cleared_band_free = 0;
  for (int x = 0; x < domain.shape().x; ++x)
    for (int y = 47; y <= 50; ++y)
      for (int z = 75; z <= 78; ++z) {
        const CellIndex index{x, y, z};
        if (!domain.active(index)) continue;
        if (cell_distance(index, last) >= 0.08 - 0.011) continue;
        ++held_band_cells;
        if (state_of(*held_snapshot, index) == State::Unknown) ++held_band_unknown;
        if (state_of(*cleared_snapshot, index) == State::Free) ++cleared_band_free;
      }
  expect(held_band_cells >= 2, "grazing terminal band overlaps domain cells");
  expect(held_band_unknown == held_band_cells, "margin must hold the terminal band (no free writes)");
  expect(cleared_band_free >= 1, "without the margin the same rays clear the band");
  // No occupancy was created either way: shell terminals never become hits.
  expect(occupied_cells(*held_snapshot).empty(), "terminal band must not gain hits");
  expect(occupied_cells(*held_snapshot) == occupied_cells(*cleared_snapshot),
         "margin must not change the occupied set");
}

void test_removal_after_real_clear_rays() {
  // A hit below the support cap is removed only by pass-through rays; the
  // same margin stays on. Endpoint hits keep their occupancy (static).
  const Vec3 origin{-1.2, -0.005, 1.5};
  const CellIndex hit{cell_at(-0.115, -0.005, 1.5)};
  const CellIndex stop{cell_at(0.685, -0.005, 1.5)};
  auto store = make_store(0.08);
  std::int64_t stamp = 1000000000;
  store.integrate(lidar_from(origin, "seed", stamp, {Vec3{-0.115, -0.005, 1.5}}));
  ++stamp;
  expect(state_of(*store.snapshot(stamp), hit) == State::Occupied, "seed endpoint is occupied");
  for (int frame = 0; frame < 3; ++frame, ++stamp)
    store.integrate(lidar_from(origin, "sweep" + std::to_string(frame), stamp,
                               {Vec3{0.685, -0.005, 1.5}}));
  const auto snapshot = store.snapshot(stamp);
  expect(state_of(*snapshot, hit) == State::Free, "pass-through rays remove the stale hit");
  expect(state_of(*snapshot, stop) == State::Occupied, "sweep endpoint stays occupied");
  // Static retention: unrelated far evidence never decays the stop hit.
  store.integrate(lidar_from(Vec3{-1.2, 0.6, 0.9}, "elsewhere", ++stamp,
                             {Vec3{0.4, 0.6, 0.8}}));
  expect(state_of(*store.snapshot(++stamp), stop) == State::Occupied,
         "occupied cell without rays is retained");
}

// A measured top cell can be crossed by rays hitting the same face a little
// farther away. The same endpoint geometry can also leave a shallow gap blind.
void test_top_hit_and_near_background() {
  const Vec3 origin{-1.2, -0.005, 1.5 + 1.085 * std::tan(M_PI / 12)};
  const Vec3 top{-0.115, -0.005, 1.5};
  const auto hit = cell_at(top.x, top.y, top.z);
  for (const double margin : {0., 0.08}) {
    auto store = make_store(margin);
    std::int64_t stamp = 1000000000;
    store.integrate(lidar_from(origin, "hit", stamp++, {top}));
    expect(state_of(*store.snapshot(stamp), hit) == State::Occupied, "top hit must be retained");
    for (int frame = 0; frame < 5; ++frame) {
      store.integrate(lidar_from(origin, "near" + std::to_string(frame), stamp++,
                                 {{top.x + 0.024, top.y, top.z}}));
    }
    const auto state = state_of(*store.snapshot(stamp), hit);
    expect(state == (margin ? State::Occupied : State::Free),
           "short miss within pullback should retain a grazing top");
    // After removal, returns much farther along the original beam clear the
    // seed. A new background inside the protected band cannot do this.
    for (int frame = 0; frame < 5; ++frame) {
      store.integrate(lidar_from(origin, "far" + std::to_string(frame), stamp++,
                                 {{top.x + .4, top.y, top.z - .4 * std::tan(M_PI / 12)}}));
    }
    expect(state_of(*store.snapshot(stamp), hit) == State::Free,
           "fresh through-rays must clear the original top after removal");
  }
}

void test_unknown_stays_blocked() {
  const Vec3 origin{-1.2, -0.005, 1.5};
  const CellIndex untouched{cell_at(0.5, 0.5, 1.7)};
  auto store = make_store(0.08);
  std::int64_t stamp = 1000000000;
  store.integrate(lidar_from(origin, "single", stamp, {Vec3{0.685, -0.005, 1.5}}));
  expect(state_of(*store.snapshot(++stamp), untouched) == State::Unknown,
         "cells without rays stay unknown");
  // The grazing margin also keeps unknown terminal-band cells unknown, and a
  // candidate query still treats unknown volume as blocked.
  store.integrate(lidar_from(Vec3{-1.2, -0.005, 1.9}, "graze", ++stamp,
                             {grazing_endpoint(-0.745 + 0.06)}));
  const auto snapshot = store.snapshot(++stamp);
  expect(state_of(*snapshot, untouched) == State::Unknown, "far unknown untouched by grazing shot");
}

void test_corridor_clears_with_margin() {
  // Mid-ray corridor cells clear under the margin; the occupied set matches
  // the marginless run exactly (no new occupied columns anywhere).
  const Vec3 origin{-1.2, -0.005, 1.5};
  std::vector<Vec3> seed{Vec3{-0.115, -0.005, 1.5}};
  std::vector<Vec3> sweeps(3, Vec3{0.685, -0.005, 1.5});
  auto held = make_store(0.08);
  auto bare = make_store(0.0);
  std::int64_t stamp = 1000000000;
  held.integrate(lidar_from(origin, "seed", stamp, seed));
  bare.integrate(lidar_from(origin, "seed", stamp, seed));
  for (int frame = 0; frame < 3; ++frame) {
    ++stamp;
    held.integrate(lidar_from(origin, "sweep" + std::to_string(frame), stamp, sweeps));
    bare.integrate(lidar_from(origin, "sweep" + std::to_string(frame), stamp, sweeps));
  }
  const auto held_snapshot = held.snapshot(++stamp);
  const auto bare_snapshot = bare.snapshot(++stamp);
  const UldDomain domain(test_geometry(), 0.02);
  std::size_t corridor_free = 0, corridor_cells = 0;
  for (int x = 26; x <= 66; ++x) {
    const CellIndex index{x, 49, 48};
    if (!domain.active(index)) continue;
    ++corridor_cells;
    if (state_of(*held_snapshot, index) == State::Free) ++corridor_free;
  }
  expect(corridor_cells >= 35, "corridor row overlaps domain cells");
  expect(corridor_free == corridor_cells, "mid-ray corridor must clear under the margin");
  expect(occupied_cells(*held_snapshot) == occupied_cells(*bare_snapshot),
         "margin never adds or removes occupancy vs the marginless run");
}

void test_depth_observations_ignore_the_margin() {
  const std::vector<Vec3> endpoints{Vec3{-0.415, -0.005, 1.5}, Vec3{0.3, 0.2, 1.2}};
  auto with_margin = make_store(0.08);
  auto without_margin = make_store(0.0);
  with_margin.integrate(depth_shot("depth0", 1000000000, endpoints));
  without_margin.integrate(depth_shot("depth0", 1000000000, endpoints));
  const auto a = with_margin.snapshot(1000000001);
  const auto b = without_margin.snapshot(1000000001);
  std::size_t compared = 0;
  bool equal = true;
  a->for_each_known_cell([&](const CellIndex& index, const CellValue& value) {
    const auto other = b->cell(index);
    ++compared;
    if (!other.known || other.value.occupied != value.occupied ||
        other.value.log_odds != value.log_odds) equal = false;
  });
  expect(compared > 0, "depth observation produced known cells");
  expect(equal, "file margin must leave depth observations byte-identical");
  expect(state_of(*a, cell_at(-0.415, -0.005, 1.5)) == State::Occupied,
         "depth endpoint below the cap is a hit");
}

void test_configuration_file_key() {
  auto pattern = (std::filesystem::temp_directory_path() / "uld-static-top-hold-XXXXXX").string();
  if (!mkdtemp(pattern.data())) throw std::runtime_error("cannot create test directory");
  const std::filesystem::path root(pattern);
  const std::string canonical =
      "{\"ceiling_z\":2.117,\"floor_z\":0.53,\"frame_id\":\"container_link\","
      "\"geometry_hash\":\"static_top_hold_geom\",\"length\":1.49,\"schema_version\":1,\"width\":1.97}";
  std::string geometry = "schema: uld_geometry_export_v1\n";
  geometry += "descriptor_sha256: " + sha256(canonical) + "\n";
  geometry += "descriptor_json: '" + canonical + "'\n";
  const auto geometry_path = root / "geometry.yaml";
  { std::ofstream out(geometry_path); out << geometry; }
  const auto make_config = [&](const std::string& extra) {
    const auto path = root / ("config_" + std::to_string(std::hash<std::string>{}(extra)) + ".yaml");
    std::ofstream out(path);
    out << "resolution_m: 0.02\ndepth_z_min_m: 0.52\ndepth_z_max_m: 6.0\nclock_domain: ros\n"
        << "cargo_support_z_max_m: 2.0\n" << extra;
    return path;
  };
  const auto plain = load_configuration(geometry_path, make_config(""));
  const auto margined = load_configuration(geometry_path, make_config("lidar_free_ray_pullback_m: 0.08\n"));
  expect(plain.lidar_free_ray_pullback_m == std::nullopt, "absent key keeps the node default path");
  expect(margined.lidar_free_ray_pullback_m && *margined.lidar_free_ray_pullback_m == 0.08,
         "file key parses");
  expect(plain.digest != margined.digest, "the margin is part of the digested identity");
  bool threw = false;
  try {
    load_configuration(geometry_path, make_config("lidar_free_ray_pullback_m: -0.01\n"));
  } catch (const Error& e) { threw = std::string(e.what()) == "INVALID_FREE_RAY_PULLBACK"; }
  expect(threw, "negative file margin must be rejected");
  // The file key reaches the store exactly like the CLI wiring does.
  ObservationStore store(margined.geometry, margined.resolution, margined.depth,
                         margined.clock_domain, margined.digest, margined.discretize_endpoints,
                         margined.structure, margined.free_ray_pullback_m,
                         margined.lidar_free_ray_pullback_m.value_or(0.0), margined.model,
                         margined.cargo_support_z_max_m);
  std::int64_t stamp = 1000000000;
  const Vec3 endpoint = grazing_endpoint(-0.745 + 0.06);
  store.integrate(lidar_from(Vec3{-1.2, -0.005, 1.9}, "graze", stamp, {endpoint}));
  const auto snapshot = store.snapshot(++stamp);
  std::size_t band_cells = 0, band_free = 0;
  const UldDomain domain(margined.geometry, margined.resolution);
  for (int x = 0; x < domain.shape().x; ++x)
    for (int y = 47; y <= 50; ++y)
      for (int z = 75; z <= 78; ++z) {
        const CellIndex index{x, y, z};
        if (!domain.active(index)) continue;
        if (cell_distance(index, endpoint) >= 0.069) continue;
        ++band_cells;
        if (state_of(*snapshot, index) == State::Free) ++band_free;
      }
  expect(band_cells >= 2 && band_free == 0, "file key wires the anti-clearing margin");
  std::filesystem::remove_all(root);
}
void test_local_surface_misses() {
  const Vec3 target{-0.335, -0.175, 1.20};
  const Vec3 origin{target.x, target.y, 1.9};
  const Vec3 through{target.x, target.y, .8};
  const auto key = cell_at(target.x, target.y, target.z);
  for (const bool enabled : {false, true}) {
    ObservationStore store(test_geometry(), .02, DepthZConfig{.52, 6.0}, "ros",
                           "local", false, {}, 0., 0., OccupancyModelConfig{}, 2., enabled);
    std::int64_t stamp = 1000000000;
    auto integrate = [&](const std::vector<Vec3>& points) {
      ++stamp;
      store.integrate(lidar_from(origin, std::to_string(stamp), stamp, points));
    };
    integrate({target});
    const std::vector<Vec3> patch{through, {target.x+.04,target.y,target.z},
        {target.x-.04,target.y,target.z}, {target.x,target.y+.04,target.z},
        {target.x,target.y-.04,target.z}};
    for (int i=0; i<4; ++i) integrate(patch);
    expect((state_of(*store.snapshot(++stamp), key) == State::Occupied) == enabled,
           "local support attenuates repeated misses only when enabled");
    for (int i=0; i<24; ++i) integrate(patch);
    expect(state_of(*store.snapshot(++stamp), key) == State::Free,
           "a persistent hole still clears with the surrounding surface present");
    for (int i=0; i<8; ++i) integrate({target});
    expect(state_of(*store.snapshot(++stamp), key) == State::Occupied, "target restored");
    for (int i=0; i<9; ++i) integrate({through});
    expect(state_of(*store.snapshot(++stamp), key) == State::Free,
           "removal restores full through-ray clearing");
  }
}
}  // namespace

void measured_top_is_pinned_to_the_observed_revision() {
  ObservationStore store(test_geometry(), .02, DepthZConfig{.52, 6.}, "ros",
                         "static_top_hold_digest", false, {}, 0., 0., {}, 2.,
                         false, RayPolicy::BoundedSurface);
  auto hit = [&](int i, double z) {
    store.integrate(lidar_from({0.,0.,1.85}, std::to_string(i), i, {{.005,.005,z}}));
  };
  for (int i=1; i<=20; ++i) hit(i, .741);
  auto first = store.snapshot(20);
  hit(21, .748);
  auto second = store.snapshot(21);
  expect(first->identity().map_revision == second->identity().map_revision, "saturation control");
  auto verify = [&](const Snapshot& snapshot, double z) {
    int count=0;
    auto surface=snapshot.surface();
    for (const auto& column : *surface) {
      if (!column.has_measured) continue;
      ++count;
      expect(column.has_occupied && std::abs(column.top_z-.75)<1e-9, "upper bound retained");
      expect(std::abs(column.measured_top_z-z)<1e-9, "height from this observation");
    }
    expect(count==1, "one measured column");
  };
  verify(*first,.741);
  verify(*second,.748);
}

int main() {
  measured_top_is_pinned_to_the_observed_revision();
  test_local_surface_misses();
  test_grazing_terminal_band_held();
  test_removal_after_real_clear_rays();
  test_top_hit_and_near_background();
  test_unknown_stays_blocked();
  test_corridor_clears_with_margin();
  test_depth_observations_ignore_the_margin();
  test_configuration_file_key();
  if (failures) {
    std::cerr << failures << " failures\n";
    return 3;
  }
  std::cout << "static top hold checks passed\n";
  return 0;
}
