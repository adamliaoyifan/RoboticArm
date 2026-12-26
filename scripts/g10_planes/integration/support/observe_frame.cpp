// ROS-free transport for one declared empty O owner and one optical frame.
// Run in the frame directory. The owner sees neither the target nor box truth.
#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/serialization.hpp"

#include <fstream>
#include <iostream>

using namespace uld_occ_observer;

int main() try {
  const auto config = load_configuration("geometry.yaml", "observer.yaml");
  ObservationStore store(config.geometry, config.resolution, config.depth,
      config.clock_domain, config.digest, config.discretize_endpoints,
      config.structure, config.free_ray_pullback_m,
      config.lidar_free_ray_pullback_m.value_or(0.), config.model,
      config.cargo_support_z_max_m, config.lidar_local_surface, config.lidar_ray_policy);
  const auto frame = YAML::LoadFile("frame.json");
  const auto initial = frame["initial"];
  const auto before = store.initialize_empty(store.published_epoch(),
      initial["initialization_id"].as<std::string>(),
      initial["declared_by"].as<std::string>(),
      initial["initialization_stamp_ns"].as<std::int64_t>());
  const auto receipt = store.integrate(observation_from_yaml(frame["observation"]));
  const auto snapshot = store.snapshot();
  YAML::Node result;
  result["before"] = identity_to_yaml(before);
  result["receipt"] = receipt_to_yaml(receipt);
  result["after"] = identity_to_yaml(snapshot->identity());
  std::cout << YAML::Dump(result) << '\n';
  if (receipt.status != "INTEGRATED") return 0;

  // Same ZYX storage and evidence-source codes as O ReadCells. No overlay
  // outside the declaration and sensor is part of this controlled fixture.
  const auto size = snapshot->domain()->shape();
  // Keep these native files separate from the private post-release view.
  std::ofstream states("native_states.bin", std::ios::binary);
  std::ofstream sources("native_sources.bin", std::ios::binary);
  for (int z = 0; z < size.z; ++z)
    for (int y = 0; y < size.y; ++y)
      for (int x = 0; x < size.x; ++x) {
        const auto cell = snapshot->cell({x, y, z});
        if (cell.value.structural || cell.value.verified_empty || cell.value.cargo_model)
          throw Error("UNEXPECTED_EMPTY_FIXTURE_OVERLAY");
        states.put(!cell.active ? 3 : !cell.known ? 0 : cell.value.occupied ? 2 : 1);
        sources.put(!cell.known ? 0 : cell.value.declared_free ? 2 : 1);
      }

  std::ofstream surface("native_columns.csv");
  surface.precision(17);
  surface << "x,y,active_count,known_count,has_occupied,top_z\n";
  const auto columns = snapshot->surface();
  for (const auto& c : *columns)
    surface << c.x << ',' << c.y << ',' << c.active_count << ',' << c.known_count
            << ',' << c.has_occupied << ',' << c.top_z << '\n';
  if (!states.flush() || !sources.flush() || !surface.flush() || !std::cout.flush())
    throw Error("INCOMPLETE_OBSERVATION_EXPORT");
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
