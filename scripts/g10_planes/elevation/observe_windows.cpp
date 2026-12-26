// Offline transport only. A single O owner integrates every window in order.
// The reference surfaces, masks and expected outcomes are never map updates.
#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/serialization.hpp"

#include <fstream>
#include <iostream>

using namespace uld_occ_observer;

namespace {
void write_snapshot(const std::string& path, const Snapshot& snapshot) {
  std::ofstream states(path + "/states.bin", std::ios::binary);
  std::ofstream sources(path + "/sources.bin", std::ios::binary);
  const auto size = snapshot.domain()->shape();
  for (int z = 0; z < size.z; ++z)
    for (int y = 0; y < size.y; ++y)
      for (int x = 0; x < size.x; ++x) {
        const auto cell = snapshot.cell({x, y, z});
        if (cell.value.structural || cell.value.verified_empty || cell.value.cargo_model)
          throw Error("UNEXPECTED_OVERLAY");
        states.put(!cell.active ? 3 : !cell.known ? 0 : cell.value.occupied ? 2 : 1);
        sources.put(!cell.known ? 0 : cell.value.declared_free ? 2 : 1);
      }
  std::ofstream surface(path + "/columns.csv");
  surface.precision(17);
  surface << "x,y,active_count,known_count,has_occupied,top_z\n";
  const auto columns = snapshot.surface();
  for (const auto& c : *columns)
    surface << c.x << ',' << c.y << ',' << c.active_count << ',' << c.known_count
            << ',' << c.has_occupied << ',' << c.top_z << '\n';
  if (!states.flush() || !sources.flush() || !surface.flush())
    throw Error("INCOMPLETE_SNAPSHOT");
}
}  // namespace

int main(int argc, char** argv) try {
  const auto config = load_configuration("geometry.yaml", "observer.yaml");
  ObservationStore store(config.geometry, config.resolution, config.depth,
      config.clock_domain, config.digest, config.discretize_endpoints,
      config.structure, config.free_ray_pullback_m,
      config.lidar_free_ray_pullback_m.value_or(0.), config.model,
      config.cargo_support_z_max_m, config.lidar_local_surface, config.lidar_ray_policy);
  const auto initial = YAML::LoadFile("initial.json");
  const auto before = store.initialize_empty(store.published_epoch(),
      initial["initialization_id"].as<std::string>(),
      initial["declared_by"].as<std::string>(),
      initial["initialization_stamp_ns"].as<std::int64_t>());
  YAML::Node baseline = identity_to_yaml(before);
  for (int window = 1; window < argc; ++window) {
    const std::string path = std::to_string(window - 1);
    YAML::Node result;
    result["before"] = YAML::Clone(baseline);
    for (int i = 0; i < std::stoi(argv[window]); ++i) {
      std::ifstream file(path + "/" + std::to_string(i) + ".json");
      if (!file) throw Error("MISSING_FRAME");
      const std::string bytes(std::istreambuf_iterator<char>(file), {});
      const auto receipt = store.integrate(observation_from_yaml(YAML::Load(bytes)));
      auto row = receipt_to_yaml(receipt);
      row["frame_sha256"] = sha256(bytes);
      result["receipts"].push_back(row);
      if (receipt.status != "INTEGRATED") {
        std::cerr << YAML::Dump(result) << '\n';
        throw Error(receipt.status);
      }
    }
    const auto snapshot = store.snapshot();
    result["after"] = identity_to_yaml(snapshot->identity());
    write_snapshot(path, *snapshot);
    std::ofstream output(path + "/observer-reply.yaml");
    output << YAML::Dump(result) << '\n';
    if (!output.flush()) throw Error("INCOMPLETE_RECEIPTS");
    baseline = result["after"];
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
