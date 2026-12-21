#include "uld_occ_observer/snapshot_repository.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace uld_occ_observer;

namespace {
void check(bool ok, const char* label) {
  if (!ok) throw std::runtime_error(label);
}
const GeometryDescriptor hull{"geometry", "artifact", .2, .2, .53, 1.53, {}};

OpticalObservation acquisition(int stamp, std::vector<Vec3> points, int epoch = 1,
                               Vec3 origin = {.01, .01, 1.21}) {
  OpticalObservation frame;
  frame.identity = {"lidar", std::to_string(stamp), "optical", "ros", "geometry",
                    static_cast<std::uint64_t>(epoch), stamp};
  frame.lidar_xyz = true;
  frame.uld_from_optical.stamp_ns = stamp;
  frame.uld_from_optical.translation = origin;
  for (auto p : points) frame.points_m.push_back({p.x-origin.x, p.y-origin.y, p.z-origin.z});
  return frame;
}

void compare(const Snapshot& baseline, const Snapshot& enabled) {
  const auto a = baseline.surface(), b = enabled.surface();
  for (std::size_t i = 0; i < a->size(); ++i) {
    const auto& x = a->at(i);
    const auto& y = b->at(i);
    check(x.has_occupied == y.has_occupied && x.top_z == y.top_z &&
          x.has_measured == y.has_measured && x.measured_top_z == y.measured_top_z &&
          x.known_count == y.known_count, "ReadMeasuredTop or surface changed");
  }
  const auto shape = enabled.domain()->shape();
  const auto left = baseline.read_cells({}, shape, 0, 65536);
  const auto right = enabled.read_cells({}, shape, 0, 65536);
  for (std::size_t i = 0; i < left.cells.size(); ++i) {
    const auto& x = left.cells[i];
    const auto& y = right.cells[i];
    check(x.known == y.known && x.value.occupied == y.value.occupied &&
          x.value.log_odds == y.value.log_odds, "OCC classification or odds changed");
  }
}

void parity(RayPolicy policy, bool discretize) {
  ObservationStore baseline(hull, .02, {}, "ros", "config", discretize, {}, 0, 0,
                            {}, {}, false, policy);
  ObservationStore enabled(hull, .02, {}, "ros", "config", discretize, {}, 0, 0,
                           {}, {}, false, policy, 0, {true, 3});
  auto integrate = [&](const OpticalObservation& input) {
    const auto a = baseline.integrate(input), b = enabled.integrate(input);
    check(a.status == "INTEGRATED" && a.status == b.status &&
          a.changed_keys == b.changed_keys && a.occupancy_changed_keys == b.occupancy_changed_keys &&
          a.free_keys == b.free_keys && a.hit_keys == b.hit_keys, "receipt parity");
    compare(*baseline.snapshot(), *enabled.snapshot());
  };
  const auto index = 55;
  const Vec3 floor{.01,.01,.53}, box{.01,.01,.78};
  integrate(acquisition(1, {floor, floor, floor}));
  const auto first = enabled.snapshot();
  check(first->elevation()[index].scan_count == 1, "one sample per scan");
  check(enabled.integrate(acquisition(1, {floor, floor, floor})).status == "ALREADY_PROCESSED",
        "duplicate refused");
  integrate(acquisition(2, {box, floor, {.01,.01,.779}}));
  const auto step = enabled.snapshot()->elevation()[index];
  check(step.scan_count == 1 && std::abs(step.mean_z_container-.7795) < 1e-12 && step.var_z_m2 == 0,
        "250 mm step must replace floor");
  integrate(acquisition(3, {{.01,.01,.784}, box}));
  const auto two = enabled.snapshot()->elevation()[index];
  check(two.scan_count == 2 && std::abs(two.mean_z_container-.78075) < 1e-12 &&
        std::abs(two.var_z_m2-1.5625e-6) < 1e-12, "population variance of scan means");
  for (int i=4; i<=14; ++i)
    integrate(acquisition(i, {box,{.03,.01,.78},{-.01,.01,.78},{.01,.03,.78},{.01,-.01,.78}}));
  const auto before = enabled.snapshot();
  integrate(acquisition(15, {{.01,.01,.788},{.03,.01,.78},{-.01,.01,.78},
                             {.01,.03,.78},{.01,-.01,.78}}));
  const auto after = enabled.snapshot();
  const auto& stats = after->elevation()[index];
  check(stats.scan_count == 3 && stats.last_stamp_ns == 15 &&
        std::abs(stats.mean_z_container - (before->elevation()[index].mean_z_container*2+.788)/3) < 1e-12,
        "capped history");
  check(before->identity().map_revision == after->identity().map_revision &&
        after->identity().observed_revision == before->identity().observed_revision+1 &&
        before->elevation_evidence_digest() != after->elevation_evidence_digest() &&
        before->elevation()[index].last_stamp_ns == 14, "immutable saturated hit");
  if (policy == RayPolicy::BoundedSurface)
    check(after->surface()->at(index).measured_top_z == .788, "measured top remains latest hit");
  for (int i=16; i<=40; ++i) integrate(acquisition(i, {{.01,.01,.49}}));
  check(!enabled.snapshot()->elevation()[index].valid(), "free clearing");
  check(first->elevation()[index].scan_count == 1 && first->elevation()[index].last_stamp_ns == 1,
        "old lease retained");
  if (policy == RayPolicy::Recorded) {
    integrate(acquisition(41, {box}));
    const auto checkpoint = enabled.checkpoint();
    check(enabled.restore(checkpoint, 1) == 2 && !enabled.snapshot()->elevation()[index].valid(),
          "checkpoint restore invalidates estimates");
  }
}

void incidence() {
  ObservationStore store(hull, .02, {}, "ros", "c", false, {}, 0, 0, {}, {}, false,
                         RayPolicy::BoundedSurface, 0, {true, 256, .005});
  const Vec3 overhead{.01,.01,1.21}, doorway{-2.49,.01,1.9};
  int stamp = 0, epoch = 1;
  auto hit = [&](Vec3 origin, double z) {
    const auto receipt = store.integrate(acquisition(++stamp, {{.01,.01,z}}, epoch, origin));
    check(receipt.status == "INTEGRATED", "incidence scan integrated");
    return store.snapshot()->elevation()[55];
  };
  check(hit(doorway,.777).scan_count == 1, "grazing-only view usable");
  const auto steep = hit(overhead,.78);
  check(steep.scan_count == 1 && steep.mean_z_container == .78, "steep upgrade replaces grazing");
  const auto ignored = hit(doorway,.777);
  check(ignored.last_stamp_ns == steep.last_stamp_ns && ignored.scan_count == 1 &&
        ignored.mean_z_container == .78, "grazing view cannot refresh elevation");
  check(std::abs(store.snapshot()->surface()->at(55).measured_top_z-.777) < 1e-12,
        "grazing hit still reaches OCC");
  check(hit({-.31,.01,1.21},.78).scan_count == 2, "comparable incidence remains usable");
  check(hit(overhead,.787).scan_count == 1 && hit(doorway,.786).scan_count == 2,
        "within-voxel step forgets incidence");
  hit(overhead,.786);
  // The voxel above the old surface starts with free-space evidence.
  ElevationStats raised;
  for (int i=0; i<10; ++i) {
    raised = hit(doorway,.7905);
    if (store.snapshot()->surface()->at(55).top_z > .80) break;
  }
  check(raised.scan_count == 1 && raised.last_stamp_ns == stamp &&
        std::abs(raised.mean_z_container-.7905) < 1e-12, "higher voxel forgets incidence");
  hit(overhead,.7905);
  // Clear only the upper voxel. Re-observing the retained lower voxel
  // must work without another occupied transition to reset its quality.
  for (int i=0; i<25; ++i) if (!hit(overhead,.49).valid()) break;
  const auto cleared = store.snapshot();
  check(!cleared->elevation()[55].valid() && cleared->surface()->at(55).has_occupied,
        "cleared top above retained voxel");
  check(hit(doorway,.786).scan_count == 1, "free transition forgets incidence");
  hit(overhead,.786);
  store.reset(epoch);
  ++epoch;
  check(hit(doorway,.78).scan_count == 1, "store reset forgets incidence");
}

void accounting() {
  static_assert(sizeof(ElevationStats) == 24);
  OccupancyGrid grid(.02);
  grid.configure_elevation(UldDomain(hull, .02), {true});
  check(grid.elevation_bytes() == 100*(24+32), "exact live stats and column bytes");
  ObservationStore store(hull, .02, {}, "ros", "c", false, {}, 0, 0, {}, {}, false,
                         RayPolicy::Recorded, 0, {true});
  SnapshotRepository repository(store);
  check(store.integrate(acquisition(1, {{.01,.01,.78}})).status == "INTEGRATED", "first hit");
  auto lease = repository.acquire(1, 0);
  auto other = repository.acquire(1, 0);
  const auto cache_bytes = sizeof(SurfaceCache) + kControlBlockBytes + 100*sizeof(ElevationStats) + 65;
  check(repository.usage().surface_cache_bytes == cache_bytes, "shared cache counted once");
  check(store.integrate(acquisition(2, {{.01,.01,.78}})).status == "INTEGRATED", "second hit");
  auto current = repository.acquire(2, 0);
  check(repository.usage().surface_cache_bytes == 2*cache_bytes, "two independent caches");
  repository.release(lease.handle);
  repository.release(other.handle);
  check(repository.usage().surface_cache_bytes == cache_bytes, "cache released");
  repository.release(current.handle);
  store.reset(1);
  check(repository.usage().surface_cache_bytes == 0, "cache ledger cleared");
  check(store.integrate(acquisition(3, {{.03,.01,.78}}, 2)).status == "INTEGRATED" &&
        !store.snapshot()->elevation()[55].valid(), "reset discards all evidence");
}

void benchmark() {
  UldDomain domain({"geometry", "artifact", 1.5, 1.98, .53, 2.01, {}}, .02);
  OccupancyGrid grid(.02);
  const auto base = grid.memoryUsage();
  grid.configure_elevation(domain, {true});
  check(grid.memoryUsage()-base == grid.elevation_bytes(), "live byte accounting");
  UldObservation frame;
  frame.origin = {.01,.01,1.21};
  for (int y=0; y<99; ++y) for (int x=0; x<75; ++x)
    frame.points.push_back(domain.center({x,y,12}));
  OccupancyDiagnostic diagnostic(ProfileMode::Off);
  OccupancyScan scan;
  grid.collect(scan, frame.origin, frame.points, domain, {}, diagnostic);
  check(scan.occupied_cells.size() == 75*99, "dense benchmark coverage");
  std::vector<double> samples;
  for (int i=1; i<=520; ++i) {
    frame.identity.stamp_ns = i;
    const auto changes = grid.apply(scan, diagnostic);
    const auto start = std::chrono::steady_clock::now();
    grid.update_elevation(frame, domain, {}, 0, scan, changes);
    const auto end = std::chrono::steady_clock::now();
    if (i > 20) samples.push_back(std::chrono::duration<double,std::milli>(end-start).count());
  }
  std::sort(samples.begin(), samples.end());
  for (const auto& c : grid.elevation()) check(c.last_stamp_ns == 520, "dense update");
  auto snapshot = std::make_shared<const Snapshot>(SnapshotIdentity{},
      std::make_shared<UldDomain>(domain.descriptor(), .02), BlockRegistry{}, nullptr,
      std::vector<std::string>{}, std::vector<std::uint32_t>{}, std::vector<double>{}, grid.elevation());
  std::cout << "grid=75x99 resolution_m=0.02 endpoints=7425 warmup=20 frames=" << samples.size()
            << " update_p50_ms=" << samples[249] << " update_p95_ms=" << samples[474]
            << " live_bytes=" << grid.elevation_bytes()
            << " snapshot_payload_bytes=" << snapshot->surface_cache_allocated_bytes()
            << " snapshot_total_bytes=" << AllocationTotals::instance().live("surface_caches")
            << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string(argv[1]) == "--benchmark") {
    benchmark();
    return 0;
  }
  parity(RayPolicy::Recorded, false);
  parity(RayPolicy::Recorded, true);
  parity(RayPolicy::BoundedSurface, false);
  incidence();
  accounting();
}
