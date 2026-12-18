#include "uld_occ_observer/configuration.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <vector>
using namespace uld_occ_observer;

#ifdef TRACE_P3
#include "branches.hpp"
#endif

using Clock = std::chrono::steady_clock;
constexpr int kFrames = 708;
constexpr double kMinRange = .6;
struct Frame {
  int receipt;
  Vec3 origin;
  std::vector<Vec3> points;
};

std::vector<Frame> read_frames(const char *filename) {
  std::ifstream input(filename, std::ios::binary);
  input.exceptions(std::ios::failbit | std::ios::badbit);
  std::vector<Frame> frames(kFrames);
  static_assert(sizeof(int) == 4 && sizeof(Vec3) == 24);
  for (int i = 0; i < kFrames; ++i) {
    int id, n;
    auto &f = frames[i];
    input.read(reinterpret_cast<char *>(&id), 4);
    input.read(reinterpret_cast<char *>(&f.receipt), 4);
    input.read(reinterpret_cast<char *>(&n), 4);
    input.read(reinterpret_cast<char *>(&f.origin), 24);
    if (id != i || n < 1 || n > 100000)
      throw std::runtime_error("bad frame");
    f.points.resize(n);
    input.read(reinterpret_cast<char *>(f.points.data()), n * sizeof(Vec3));
  }
  if (input.peek() != EOF)
    throw std::runtime_error("unexpected extra frames");
  return frames;
}

int main(int argc, char **argv) {
  if (argc != 4)
    return 2;
  std::string path = argv[1], out = argv[3];
#ifdef TRACE_P3
  if (out != "bounded")
    return 2;
  load_rays();
#else
  if (out != "base10" && out != "rec20" && out != "native")
    return 2;
#endif
  const bool bounded = out == "bounded" || out == "native";
  const int mm = out == "rec20" ? 20 : 10;
  auto cfg =
      load_configuration(path + "/geometry.yaml", path + "/observer.yaml");
  cfg.resolution = mm * .001;
  UldDomain domain(cfg.geometry, cfg.resolution);
  auto shape = domain.shape();
  OccupancyGrid grid(cfg.resolution, 64u * 1024 * 1024, cfg.model);
  OccupancyDiagnostic diag(ProfileMode::Off);
  std::vector<uint8_t> state(shape.x * shape.y * shape.z, 3);
  auto key = [&](CellIndex c) { return (c.z * shape.y + c.y) * shape.x + c.x; };
  for (int z = 0; z < shape.z; ++z)
    for (int y = 0; y < shape.y; ++y)
      for (int x = 0; x < shape.x; ++x) {
        CellIndex c{x, y, z};
        if (domain.active(c))
          state[key(c)] = 0;
      }
  std::ifstream positions("layer" + std::to_string(mm) + ".txt");
  std::vector<CellIndex> cells;
  CellIndex cell;
  while (positions >> cell.x >> cell.y >> cell.z)
    cells.push_back(cell);
  if (cells.size() != (mm == 10 ? 834 : 361))
    throw std::runtime_error("unexpected targets");
  std::ofstream states(out + ".states", std::ios::binary), trace(out + ".csv");
  trace << "frame,raw,kept,hits,free,collect_ns,apply_ns\n";
  const auto frames = read_frames(argv[2]);
  for (int i = 0; i < kFrames; ++i) {
    const auto &f = frames[i];
    const auto o = f.origin;
    std::vector<Vec3> xyz;
    std::vector<uint8_t> terminal;
    for (auto p : f.points) {
      if (std::hypot(p.x - o.x, p.y - o.y, p.z - o.z) < kMinRange)
        continue;
      xyz.push_back(p);
      terminal.push_back(p.z >= cfg.cargo_support_z_max_m.value());
    }
    if (xyz.empty())
      throw std::runtime_error("unexpected empty scan");
    OccupancyScan scan;
    auto start = Clock::now();
    grid.collect(scan, o, xyz, domain,
                 {cfg.discretize_endpoints, &terminal,
                  std::max(cfg.free_ray_pullback_m,
                           cfg.lidar_free_ray_pullback_m.value_or(0.)),
                  cfg.lidar_local_surface,
                  bounded ? RayPolicy::BoundedSurface : RayPolicy::Recorded},
                 diag);
    auto collected = Clock::now();
#ifdef TRACE_P3
    diagnose(i, domain, grid, scan, f.points, o);
#endif
    auto ready = Clock::now();
    auto updates = grid.apply(scan, diag);
    auto end = Clock::now();
    for (const auto &change : updates)
      state.at(key(change.index)) = change.occupied ? 2 : 1;
    for (auto c : cells)
      states.put(state.at(key(c)));
    trace << i << "," << f.points.size() << "," << xyz.size() << ","
          << scan.occupied_cells.size() << "," << scan.free_cells.size() << ","
          << std::chrono::duration_cast<std::chrono::nanoseconds>(collected -
                                                                  start)
                 .count()
          << ","
          << std::chrono::duration_cast<std::chrono::nanoseconds>(end - ready)
                 .count()
          << std::endl;
  }
  states.close();
  trace.close();
#ifdef TRACE_P3
  report.close();
  if (!report.good())
    return 5;
  grid.tree_->expand();
  auto expanded = state;
  for (auto &v : expanded)
    if (v != 3)
      v = 0;
  grid.forEachLeaf([&](CellIndex c, float) {
    expanded.at(key(c)) = grid.occupied(c) ? 2 : 1;
  });
  if (expanded != state)
    throw std::runtime_error("expanded occupancy mismatch");
#endif
  grid.validateLeaves(domain);
  for (int z = 0; z < shape.z; ++z)
    for (int y = 0; y < shape.y; ++y)
      for (int x = 0; x < shape.x; ++x) {
        CellIndex c{x, y, z};
        if (domain.active(c) && grid.occupied(c) != (state.at(key(c)) == 2))
          throw std::runtime_error("occupancy mismatch");
      }
  std::ofstream bin(out + ".u8", std::ios::binary);
  bin.write(reinterpret_cast<char *>(state.data()), state.size());
  bin.close();
  return states.good() && bin.good() && trace.good() ? 0 : 5;
}
