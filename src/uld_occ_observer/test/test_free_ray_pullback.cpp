#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/occupancy_grid.hpp"
#include "uld_occ_observer/observer.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <unistd.h>

using namespace uld_occ_observer;

namespace {

void require(bool cond, const char* msg) {
  if (!cond) throw Error(msg);
}

GeometryDescriptor test_geometry() {
  GeometryDescriptor g;
  g.geometry_hash = "pullback_test_geom";
  g.artifact_digest = "pullback_test_digest";
  g.length = 1.49;
  g.width = 1.97;
  g.floor_z = 0.53;
  g.ceiling_z = 2.01;
  return g;
}

std::set<CellIndex> to_set(const std::vector<octomap::OcTreeKey>& keys) {
  std::set<CellIndex> out;
  for (const auto& k : keys) out.insert(cell_index_from_key(k));
  return out;
}

std::set<CellIndex> to_set(const octomap::KeySet& keys) {
  std::set<CellIndex> out;
  for (const auto& k : keys) out.insert(cell_index_from_key(k));
  return out;
}

void test_invalid_pullback_rejected(const UldDomain& domain) {
  OccupancyGrid grid(0.01);
  OccupancyDiagnostic diag(ProfileMode::Off);
  OccupancyScan scan;
  for (double bad : {-0.001, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    bool threw = false;
    try {
      grid.collect(scan, Vec3{-0.5, 0.0, 1.2}, {Vec3{0.2, 0.0, 1.2}}, domain,
                   OccupancyScanOptions{false, nullptr, bad}, diag);
    } catch (const Error& e) {
      threw = std::string(e.what()) == "INVALID_FREE_RAY_PULLBACK";
    }
    require(threw, "invalid pullback must throw INVALID_FREE_RAY_PULLBACK");
  }
  bool store_threw = false;
  try {
    ObservationStore store(test_geometry(), 0.01, DepthZConfig{0.1, 4.0},
                           "test", "cfg_digest", false, {}, 0.0, -0.02);
  } catch (const Error& e) {
    store_threw = std::string(e.what()) == "INVALID_FREE_RAY_PULLBACK";
  }
  require(store_threw, "ObservationStore must reject negative lidar_free_ray_pullback_m");
}

void test_axial_and_diagonal_pullback_distance_guard(const UldDomain& domain) {
  const double res = 0.01;
  for (bool discretize : {false, true}) {
    for (double pullback : {0.025, 0.030}) {
      struct Case {
        Vec3 origin;
        Vec3 endpoint;
      };
      const std::vector<Case> cases = {
          {Vec3{-0.60, 0.00, 1.20}, Vec3{0.205, 0.005, 1.205}},   // +X axial
          {Vec3{0.10, 0.00, 1.80}, Vec3{0.105, 0.005, 1.005}},    // -Z vertical (looking down at box top)
          {Vec3{-0.50, -0.50, 1.60}, Vec3{0.205, 0.205, 0.895}},  // 3D diagonal
      };
      for (const auto& c : cases) {
        OccupancyGrid g0(res), gp(res);
        OccupancyDiagnostic d0(ProfileMode::Off), dp(ProfileMode::Off);
        OccupancyScan s0, sp;
        g0.collect(s0, c.origin, {c.endpoint}, domain, OccupancyScanOptions{discretize, nullptr, 0.0}, d0);
        gp.collect(sp, c.origin, {c.endpoint}, domain, OccupancyScanOptions{discretize, nullptr, pullback}, dp);

        require(to_set(sp.occupied_cells) == to_set(s0.occupied_cells),
                "occupied cells must be 100% identical regardless of pullback");
        require(sp.pullback_short_rays == 0, "long ray must not count as short");
        require(sp.free_cells.size() < s0.free_cells.size(), "pullback must reduce near-endpoint free cells");
        require(!sp.free_cells.empty(), "far-ahead free cells must remain present");

        const auto ep_om = domain.octomap_coordinates(c.endpoint);
        for (const auto& key : sp.free_cells) {
          const auto idx = cell_index_from_key(key);
          const Vec3 center = domain.center(idx);
          const auto c_om = domain.octomap_coordinates(center);
          const double dist = std::sqrt((c_om.x - ep_om.x) * (c_om.x - ep_om.x) +
                                        (c_om.y - ep_om.y) * (c_om.y - ep_om.y) +
                                        (c_om.z - ep_om.z) * (c_om.z - ep_om.z));
          require(dist >= pullback - 1e-6, "no free cell center may lie within free_ray_pullback_m of endpoint");
        }
      }
    }
  }
}

void test_short_ray_skips_free_keeps_occupied(const UldDomain& domain) {
  OccupancyGrid grid(0.01);
  OccupancyDiagnostic diag(ProfileMode::Off);
  OccupancyScan scan;
  const Vec3 origin{0.005, 0.005, 1.020};
  const Vec3 endpoint{0.005, 0.005, 1.005};  // 1.5 cm < 2.5 cm pullback
  grid.collect(scan, origin, {endpoint}, domain, OccupancyScanOptions{false, nullptr, 0.025}, diag);
  require(scan.pullback_short_rays == 1, "short ray must increment pullback_short_rays");
  require(scan.free_cells.empty(), "short ray must emit zero free cells");
  require(scan.occupied_cells.size() == 1, "short ray must still mark occupied endpoint");
}

void test_self_carving_prevented_and_lidar_only_store_option() {
  const auto geom = test_geometry();
  const double res = 0.01;
  // Simulate Mid-360 +/-1.5 cm Z-noise on a flat box top at z=1.005 m:
  // Frame 1 hits z=1.005 m; Frame 2 hits 1.5 cm deeper at z=0.990 m from sensor overhead at z=1.60 m.
  auto make_obs = [&](bool lidar_xyz, double z_hit, std::int64_t stamp, const std::string& id) {
    OpticalObservation obs;
    obs.identity = {lidar_xyz ? "livox" : "d555", id, "optical", "test", geom.geometry_hash, 1, stamp};
    obs.uld_from_optical.stamp_ns = stamp;
    obs.uld_from_optical.translation = Vec3{0.005, 0.005, 1.605};
    obs.lidar_xyz = lidar_xyz;
    obs.points_m = {Vec3{0.0, 0.0, z_hit - 1.605}};  // Transformed -> (0.005, 0.005, z_hit)
    if (!lidar_xyz) {
      // Depth preprocessor requires positive optical Z; flip camera -Z down via rotation.
      obs.uld_from_optical.rotation = {1, 0, 0, 0, -1, 0, 0, 0, -1};
      obs.points_m = {Vec3{0.0, 0.0, 1.605 - z_hit}};
    }
    return obs;
  };

  // Baseline (pullback=0): Frame 2 carves Frame 1's z=1.005 voxel with a free miss ray.
  ObservationStore store0(geom, res, DepthZConfig{0.1, 4.0}, "test", "d0", false, {}, 0.0, 0.0);
  store0.integrate(make_obs(true, 1.005, 1000, "f1"));
  auto snap0_before = store0.snapshot(1000);
  store0.integrate(make_obs(true, 0.990, 2000, "f2"));
  auto snap0_after = store0.snapshot(2000);

  // Pullback=0.025 (lidar-only): Frame 2 must NOT carve z=1.005; cells well above box top still become free.
  ObservationStore storeP(geom, res, DepthZConfig{0.1, 4.0}, "test", "dP", false, {}, 0.0, 0.025);
  storeP.integrate(make_obs(true, 1.005, 1000, "f1"));
  storeP.integrate(make_obs(true, 0.990, 2000, "f2"));
  auto snapP_after = storeP.snapshot(2000);

  const CellIndex top_cell = store0.domain()->index_of(Vec3{0.005, 0.005, 1.005}).value();
  const CellIndex clear_cell = store0.domain()->index_of(Vec3{0.005, 0.005, 1.305}).value();
  const auto c_before = snap0_before->cell(top_cell);
  const auto c_after_p = snapP_after->cell(top_cell);
  const auto c_clear_p = snapP_after->cell(clear_cell);
  require(c_before.known && c_before.value.occupied, "f1 sets top_cell occupied");
  require(c_after_p.known && c_after_p.value.occupied, "pullback preserves top_cell occupied");
  require(c_clear_p.known && !c_clear_p.value.occupied, "pullback still clears space well above box");

  // Verify exact log-odds drop occurred in baseline vs zero drop with pullback via direct OccupancyGrid.
  OccupancyGrid g0(res), gP(res);
  OccupancyDiagnostic diag(ProfileMode::Off);
  OccupancyScan sc1, sc2;
  g0.collect(sc1, Vec3{0.005, 0.005, 1.605}, {Vec3{0.005, 0.005, 1.005}}, *store0.domain(),
             OccupancyScanOptions{false, nullptr, 0.0}, diag);
  g0.apply(sc1, diag);
  g0.collect(sc2, Vec3{0.005, 0.005, 1.605}, {Vec3{0.005, 0.005, 0.990}}, *store0.domain(),
             OccupancyScanOptions{false, nullptr, 0.0}, diag);
  auto m0 = g0.apply(sc2, diag);
  bool baseline_carved = false;
  for (const auto& m : m0) {
    if (m.index == top_cell && !m.hit && m.new_log_odds < m.old_log_odds) baseline_carved = true;
  }
  require(baseline_carved, "baseline (pullback=0) must demonstrate self-carving on 1.5 cm deeper return");

  gP.collect(sc1, Vec3{0.005, 0.005, 1.605}, {Vec3{0.005, 0.005, 1.005}}, *store0.domain(),
             OccupancyScanOptions{false, nullptr, 0.025}, diag);
  gP.apply(sc1, diag);
  gP.collect(sc2, Vec3{0.005, 0.005, 1.605}, {Vec3{0.005, 0.005, 0.990}}, *store0.domain(),
             OccupancyScanOptions{false, nullptr, 0.025}, diag);
  auto mP = gP.apply(sc2, diag);
  for (const auto& m : mP) {
    require(!(m.index == top_cell && !m.hit), "pullback=0.025 must prevent free-ray carving of top_cell");
  }

  // Verify lidar_free_ray_pullback_m does NOT alter non-lidar (depth) observations.
  ObservationStore store_depth_ref(geom, res, DepthZConfig{0.1, 4.0}, "test", "dref", false, {}, 0.0, 0.0);
  ObservationStore store_depth_lp(geom, res, DepthZConfig{0.1, 4.0}, "test", "dlp", false, {}, 0.0, 0.030);
  auto r_ref = store_depth_ref.integrate(make_obs(false, 1.005, 1000, "d1"));
  auto r_lp = store_depth_lp.integrate(make_obs(false, 1.005, 1000, "d1"));
  require(r_ref.free_keys == r_lp.free_keys && r_ref.hit_keys == r_lp.hit_keys,
          "lidar_free_ray_pullback_m must leave depth observations unchanged");
}

void test_cargo_support_z_max_keeps_ceiling_off_the_column() {
  GeometryDescriptor geom;
  geom.geometry_hash = "support_z_geom";
  geom.artifact_digest = "support_z_digest";
  geom.length = 1.49;
  geom.width = 1.97;
  geom.floor_z = 0.53;
  geom.ceiling_z = 2.117;
  const double res = 0.01;
  ObservationStore store(geom, res, DepthZConfig{0.1, 4.0}, "test", "support_z",
                         false, {}, 0.0, 0.0, {}, 2.0);
  const Vec3 origin{0.0, 0.0, 1.20};
  const Vec3 cargo{0.10, 0.0, 0.80};
  const Vec3 shell{0.10, 0.0, 2.10};
  OpticalObservation obs;
  obs.identity = {"livox", "both", "optical", "test", geom.geometry_hash,
                  store.published_epoch(), 1000};
  obs.uld_from_optical.stamp_ns = 1000;
  obs.uld_from_optical.translation = origin;
  obs.lidar_xyz = true;
  obs.points_m = {Vec3{cargo.x - origin.x, cargo.y - origin.y, cargo.z - origin.z},
                  Vec3{shell.x - origin.x, shell.y - origin.y, shell.z - origin.z}};
  require(store.integrate(obs).status == "INTEGRATED", "support-z cloud rejected");
  const auto snap = store.snapshot(1000);
  const auto cargo_index = snap->domain()->index_of(cargo);
  const auto shell_index = snap->domain()->index_of(shell);
  require(cargo_index && shell_index, "endpoints outside the hull");
  require(snap->cell(*cargo_index).value.occupied, "cargo below 2 m must stay occupied");
  require(!snap->cell(*shell_index).value.occupied, "lidar at or above 2 m must not occupy");
  const auto column = static_cast<std::size_t>(cargo_index->y) * snap->domain()->shape().x
                      + cargo_index->x;
  const auto& face = snap->surface()->at(column);
  require(face.has_occupied && face.top_z < 2.0, "column support must stay below 2 m");

  ObservationStore depth(geom, res, DepthZConfig{0.1, 4.0}, "test", "support_z_depth",
                         false, {}, 0.0, 0.0, {}, 2.0);
  OpticalObservation optical;
  optical.identity = {"d555", "roof", "optical", "test", geom.geometry_hash,
                      depth.published_epoch(), 1000};
  optical.uld_from_optical.stamp_ns = 1000;
  optical.points_m = {shell};
  require(depth.integrate(optical).status == "INTEGRATED", "depth cloud rejected");
  require(depth.snapshot(1000)->cell(*shell_index).value.occupied,
          "the 2 m cut applies to lidar only");
}

void test_occupancy_model_validation_and_dual_gating() {
  for (const auto bad : std::vector<OccupancyModelConfig>{
           {0.5, 0.4, 0.5, 0.1192, 0.971},
           {0.7, 0.5, 0.5, 0.1192, 0.971},
           {0.7, 0.4, 0.1192, 0.1192, 0.971},
           {0.7, 0.4, 0.971, 0.1192, 0.971},
           {std::numeric_limits<double>::quiet_NaN(), 0.4, 0.5, 0.1192, 0.971},
       }) {
    bool threw = false;
    try {
      bad.validate();
    } catch (const Error& e) {
      threw = std::string(e.what()) == "INVALID_OCCUPANCY_MODEL";
    }
    require(threw, "invalid OccupancyModelConfig must throw INVALID_OCCUPANCY_MODEL");
  }

  const auto geom = test_geometry();
  const double res = 0.01;
  OccupancyModelConfig dual{0.60, 0.45, 0.65, 0.1192, 0.971};
  ObservationStore store(geom, res, DepthZConfig{0.1, 4.0}, "test", "dual_digest",
                         false, {}, 0.0, 0.030, dual);
  const CellIndex target = store.domain()->index_of(Vec3{0.005, 0.005, 1.005}).value();

  auto make_hit = [&](std::int64_t stamp, const std::string& id) {
    OpticalObservation obs;
    obs.identity = {"livox", id, "optical", "test", geom.geometry_hash, store.published_epoch(), stamp};
    obs.uld_from_optical.stamp_ns = stamp;
    obs.uld_from_optical.translation = Vec3{0.005, 0.005, 1.605};
    obs.lidar_xyz = true;
    obs.points_m = {Vec3{0.0, 0.0, 1.005 - 1.605}};
    return obs;
  };
  auto make_clear = [&](std::int64_t stamp, const std::string& id) {
    OpticalObservation obs;
    obs.identity = {"livox", id, "optical", "test", geom.geometry_hash, store.published_epoch(), stamp};
    obs.uld_from_optical.stamp_ns = stamp;
    obs.uld_from_optical.translation = Vec3{0.005, 0.005, 1.605};
    obs.lidar_xyz = true;
    obs.points_m = {Vec3{0.0, 0.0, 0.605 - 1.605}};  // 40 cm below target -> clears target
    return obs;
  };

  // 1st hit: single-point spike must NOT become occupied under 2-hit threshold (0.60 < 0.65).
  store.integrate(make_hit(1000, "h1"));
  auto s1 = store.snapshot(1000);
  const auto c1 = s1->cell(target);
  require(c1.known && !c1.value.occupied && c1.value.log_odds > 0.0f,
          "single hit under dual-gating must remain non-occupied");

  // Checkpoint + restore must preserve non-occupied status for log_odds in (0, occ_threshold_lo).
  const auto cp = store.checkpoint();
  ObservationStore restored(geom, res, DepthZConfig{0.1, 4.0}, "test", "dual_digest",
                            false, {}, 0.0, 0.030, dual);
  restored.restore(cp, restored.published_epoch());
  const auto cr = restored.snapshot(1000)->cell(target);
  require(cr.known && !cr.value.occupied,
          "restore must use configured occupancy_threshold_log_odds, not 0.0f");

  // 2nd hit: crosses 0.65 -> becomes occupied.
  store.integrate(make_hit(2000, "h2"));
  require(store.snapshot(2000)->cell(target).value.occupied,
          "second independent hit must mark cell occupied");

  // Saturate then verify 9 grazing misses retain occupied, while sustained misses (20) clear it.
  for (int i = 0; i < 8; ++i) store.integrate(make_hit(3000 + i * 100, "sat_" + std::to_string(i)));
  for (int i = 0; i < 9; ++i) store.integrate(make_clear(5000 + i * 100, "miss9_" + std::to_string(i)));
  require(store.snapshot(6000)->cell(target).value.occupied,
          "saturated surface must survive 9 grazing misses under prob_miss=0.45");
  for (int i = 0; i < 20; ++i) store.integrate(make_clear(7000 + i * 100, "miss20_" + std::to_string(i)));
  require(!store.snapshot(9000)->cell(target).value.occupied,
          "sustained misses after box removal must clear occupied back to free");
}

}  // namespace

int main() {
  const auto geom = test_geometry();
  const UldDomain domain(geom, 0.01);
  test_invalid_pullback_rejected(domain);
  test_axial_and_diagonal_pullback_distance_guard(domain);
  test_short_ray_skips_free_keeps_occupied(domain);
  test_self_carving_prevented_and_lidar_only_store_option();
  test_cargo_support_z_max_keeps_ceiling_off_the_column();
  test_occupancy_model_validation_and_dual_gating();
  std::cout << "observer_free_ray_pullback_checks=pass" << std::endl;
  return 0;
}
