#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/checkpoint_io.hpp"
#include "uld_occ_observer/serialization.hpp"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <fstream>
using namespace uld_occ_observer;

int main(int argc, char** argv) try {
  if (argc != 2) return 1;
  const std::string root = std::string(argv[1]) + "/";
  auto c = load_configuration(root+"geometry.yaml",root+"observer.yaml");
  if (c.lidar_ray_policy != RayPolicy::Recorded) return 2;
  ObservationStore store(c.geometry,c.resolution,c.depth,c.clock_domain,c.digest,
      c.discretize_endpoints,c.structure,c.free_ray_pullback_m,
      c.lidar_free_ray_pullback_m.value_or(0.),c.model,std::nullopt,
      c.lidar_local_surface,c.lidar_ray_policy);
  const auto started = std::chrono::steady_clock::now();
  store.restore(read_checkpoint(root+"map.checkpoint"),1);
  const auto elapsed = std::chrono::steady_clock::now() - started;
  if (const char* path = std::getenv("R1948_RESTORE_TIMING")) {
    std::ofstream timing(path);
    timing << std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count() << '\n';
    if (!timing.flush()) return 5;
  }
  auto snapshot = store.snapshot();
  auto size = snapshot->domain()->shape();
  std::cout << YAML::Dump(identity_to_yaml(snapshot->identity())) << std::endl;
  std::cout << "xyz: [" << size.x << ", " << size.y << ", " << size.z << "]\n";
  if (!snapshot->cargo_geometry_records().empty() || !snapshot->cargo_sensor_free_indices().empty()) return 3;
  std::ofstream volume("native.bin",std::ios::binary);
  for(int z=0;z<size.z;++z) for(int y=0;y<size.y;++y) for(int x=0;x<size.x;++x) {
    auto cell=snapshot->cell({x,y,z});
    volume.put(!cell.active ? 3 : !cell.known ? 0 : cell.value.occupied ? 2 : 1);
  }
  std::ofstream surface("columns.csv");
  surface.precision(17);
  surface << "x,y,active,known,occupied,top_z\n";
  auto columns=snapshot->surface();
  for(auto& col:*columns)
    surface << col.x << ',' << col.y << ',' << col.active_count << ',' << col.known_count << ','
            << col.has_occupied << ',' << col.top_z << '\n';
  return volume.good() && surface.good() ? 0 : 4;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 6;
}
