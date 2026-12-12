// Offline N4 adapter. One fresh installed O store per three-view world.
#include <uld_occ_observer/configuration.hpp>
#include <uld_occ_observer/serialization.hpp>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

namespace fs = std::filesystem;
namespace occ = uld_occ_observer;

namespace {
occ::OpticalObservation read_frame(const fs::path& path, const occ::ObserverConfiguration& cfg) {
  const auto meta = YAML::LoadFile(path / "frame.json");
  const auto stamp = meta["stamp_ns"].as<std::int64_t>();
  const auto origin = meta["origin_container"].as<std::array<double, 3>>();
  const auto count = meta["points"].as<std::size_t>();
  // Little-endian int32 XYZ micrometres in row order, followed by one terminal byte per ray.
  static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
  std::ifstream input(path / "rays.bin", std::ios::binary);
  input.exceptions(std::ios::failbit | std::ios::badbit);
  const auto size = fs::file_size(path / "rays.bin");
  if (!count || size % 13 || size / 13 != count) throw occ::Error("N4_RAY_COUNT");
  std::string bytes(size, '\0');
  input.read(bytes.data(), size);
  if (occ::sha256(bytes) != meta["rays_sha256"].as<std::string>())
    throw occ::Error("N4_RAY_DIGEST");

  occ::OpticalObservation frame;
  frame.identity = {"N4", "view-" + path.filename().string(), "lidar", cfg.clock_domain,
                    cfg.geometry.geometry_hash, 1, stamp};
  frame.lidar_xyz = true;
  frame.uld_from_optical.translation = {origin[0], origin[1], origin[2]};
  frame.uld_from_optical.stamp_ns = stamp;
  frame.points_m.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    std::int32_t xyz[3];
    std::memcpy(xyz, bytes.data() + i * sizeof(xyz), sizeof(xyz));
    frame.points_m.push_back({xyz[0] / 1e6, xyz[1] / 1e6, xyz[2] / 1e6});
  }
  frame.structure_terminal.assign(bytes.end() - count, bytes.end());
  return frame;
}

void write_grid(const fs::path& path, const occ::Snapshot& snapshot) {
  const auto& domain = *snapshot.domain();
  const auto n = domain.shape();
  const auto offset = [n](occ::CellIndex i) { return i.x + n.x * (i.y + n.y * i.z); };
  std::vector<std::uint8_t> states(n.x * n.y * n.z), sources(states.size());
  for (int z = 0; z < n.z; ++z)
    for (int y = 0; y < n.y; ++y)
      for (int x = 0; x < n.x; ++x)
        if (!domain.active({x, y, z})) states[offset({x, y, z})] = 3;

  // Match ReadCellsV2 state and evidence_source codes, including inactive voxels.
  snapshot.for_each_known_cell([&](const occ::CellIndex& i, const occ::CellValue& cell) {
    const auto j = offset(i);
    if (states.at(j) == 3) throw occ::Error("N4_INACTIVE_KNOWN");
    states[j] = cell.occupied ? 2 : 1;
    sources[j] = cell.cargo_model ? 5 : cell.structural ? 3 : cell.verified_empty ? 4
                                       : cell.declared_free ? 2 : 1;
  });
  std::ofstream cells(path / "voxels.bin", std::ios::binary);
  cells.exceptions(std::ios::failbit | std::ios::badbit);
  for (const auto* block : {&states, &sources})
    cells.write(reinterpret_cast<const char*>(block->data()), block->size());
  cells.close();

  std::ofstream columns(path / "columns.tsv");
  columns.exceptions(std::ios::failbit | std::ios::badbit);
  columns << std::setprecision(17);
  const auto surface = snapshot.surface();
  for (const auto& col : *surface)
    columns << col.x << '\t' << col.y << '\t' << col.active_count << '\t' << col.known_count
            << '\t' << col.has_occupied << '\t' << col.top_z << '\n';
  columns.close();
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 4) return 2;
  int stage = 0;
  try {
    const auto cfg = occ::load_configuration(argv[1], argv[2]);
    occ::ObservationStore store(cfg.geometry, cfg.resolution, cfg.depth, cfg.clock_domain, cfg.digest,
        cfg.discretize_endpoints, cfg.structure, cfg.free_ray_pullback_m, 0., cfg.model,
        cfg.cargo_support_z_max_m);
    for (; stage < 3; ++stage) {
      const auto path = fs::path(argv[3]) / std::to_string(stage);
      const auto frame = read_frame(path, cfg);
      const auto update = store.integrate(frame);
      auto receipt = occ::receipt_to_yaml(update);
      receipt["resolution_m"] = cfg.resolution;
      const bool integrated = update.status == "INTEGRATED" && (update.free_keys || update.hit_keys);
      auto snapshot = integrated ? store.snapshot(frame.identity.stamp_ns) : nullptr;
      if (snapshot) receipt["snapshot"] = occ::identity_to_yaml(snapshot->identity());
      std::ofstream output(path / "receipt.yaml");
      output.exceptions(std::ios::failbit | std::ios::badbit);
      output << receipt;
      output.close();
      if (!integrated)
        throw occ::Error(update.status == "INTEGRATED" ? "N4_NO_OBSERVED_CELLS" : update.status);
      write_grid(path, *snapshot);
    }
  } catch (const std::exception& error) {
    std::cerr << "N4 stage " << stage << " " << error.what() << '\n';
    return 1;
  }
}
