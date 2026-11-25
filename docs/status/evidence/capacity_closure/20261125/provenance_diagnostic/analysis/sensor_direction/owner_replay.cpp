// Diagnostic only: consume archived sensor DTOs through the installed O owner.
#include "uld_occ_observer/configuration.hpp"
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace uld_occ_observer;
int main(int argc, char** argv) {
  if (argc != 5) return 2;
  try {
    const auto config = load_configuration(argv[1], argv[2]);
    const auto input = YAML::LoadFile(argv[3]);
    ObservationStore store(config.geometry, config.resolution, config.depth,
        config.clock_domain, config.digest, config.discretize_endpoints, config.structure);
    std::ofstream out(argv[4]);
    if (!out) throw std::runtime_error("OUTPUT_UNAVAILABLE");
    out << std::setprecision(17);
    int frame = 0;
    for (const auto& item : input["frames"]) {
      ++frame;
      OpticalObservation observation;
      const auto stamp = frame * 100000000LL;
      observation.identity = {"livox", "frame"+std::to_string(frame), "sensor",
          config.clock_domain, config.geometry.geometry_hash, 1, stamp};
      observation.lidar_xyz = true;
      observation.uld_from_optical.stamp_ns = stamp;
      const auto r = input["rotation"].as<std::vector<double>>();
      if (r.size() != 9) throw std::runtime_error("ROTATION_SIZE");
      std::copy(r.begin(), r.end(), observation.uld_from_optical.rotation.begin());
      const auto t = input["translation"].as<std::vector<double>>();
      observation.uld_from_optical.translation = {t.at(0), t.at(1), t.at(2)};
      std::ifstream data(item.as<std::string>(), std::ios::binary);
      if (!data) throw std::runtime_error("INPUT_UNAVAILABLE");
      double xyz[3];
      while (data.read(reinterpret_cast<char*>(xyz), sizeof(xyz)))
        observation.points_m.push_back({xyz[0], xyz[1], xyz[2]});
      if (!data.eof() || data.gcount() != 0) throw std::runtime_error("INCOMPLETE_XYZ");
      auto start = std::chrono::steady_clock::now();
      const auto receipt = store.integrate(observation);
      if (receipt.status != "INTEGRATED" || receipt.identity.observed_revision != unsigned(frame))
        throw std::runtime_error("UNEXPECTED_RECEIPT:"+receipt.status);
      auto snapshot = store.snapshot(stamp);
      out << "{\"frame\":" << frame << ",\"status\":\"" << receipt.status
          << "\",\"map_revision\":" << receipt.identity.map_revision
          << ",\"observed_revision\":" << receipt.identity.observed_revision
          << ",\"raw_points\":" << receipt.raw_points
          << ",\"accepted_points\":" << receipt.accepted_points
          << ",\"free_keys\":" << receipt.free_keys << ",\"hit_keys\":" << receipt.hit_keys
          << ",\"cells\":[";
      bool first = true;
      snapshot->for_each_known_cell([&](const CellIndex& key, const CellValue& value) {
        if (!store.domain()->active(key)) return;
        if (!first) out << ',';
        first = false;
        out << '[' << key.x << ',' << key.y << ',' << key.z << ','
            << (value.occupied ? 2 : 1) << ',' << value.log_odds << ']';
      });
      out << "],\"bottom_endpoints\":["; first = true;
      for (std::size_t i=0; i<observation.points_m.size(); ++i) {
        const auto& point = observation.points_m[i];
        if (!finite(point)) continue;
        const auto p = observation.uld_from_optical.apply(point);
        const auto key = store.domain()->index_of(p);
        if (!key || key->z != 0 || !store.domain()->active(*key)) continue;
        if (!first) out << ',';
        first=false;
        out << '[' << i << ',' << key->x << ',' << key->y << ',' << p.x << ',' << p.y << ',' << p.z << ']';
      }
      out << "],\"surface\":["; first=true;
      for (const auto& column : *snapshot->surface()) {
        if (!first) out << ',';
        first=false;
        out << '[' << column.x << ',' << column.y << ',' << column.active_count << ','
            << column.known_count << ',' << column.sensor_known_count << ','
            << (column.has_occupied ? 1 : 0) << ',' << column.top_z << ']';
      }
      out << "],\"elapsed_s\":" << std::chrono::duration<double>(
          std::chrono::steady_clock::now()-start).count() << "}\n";
      out.flush();
      if (!out) throw std::runtime_error("OUTPUT_WRITE_FAILED");
    }
    return frame == 3 ? 0 : 3;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
