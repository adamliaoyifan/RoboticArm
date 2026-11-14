#include "uld_occ_observer/observation_fingerprint.hpp"
#include "uld_occ_observer/observer.hpp"
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <random>
#include <sstream>
using namespace uld_occ_observer;
namespace {
std::string legacy_fingerprint(const OpticalObservation& observation) {
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(17);
  const auto& id = observation.identity;
  stream << id.stamp_ns << ':' << id.epoch << ':' << std::quoted(id.optical_frame)
         << std::quoted(id.clock_domain) << std::quoted(id.geometry_hash) << observation.lidar_xyz;
  for (double value : observation.uld_from_optical.rotation) stream << ':' << value;
  const auto& t = observation.uld_from_optical.translation;
  stream << ':' << t.x << ':' << t.y << ':' << t.z << ':' << observation.uld_from_optical.stamp_ns;
  for (const auto& point : observation.points_m)
    stream << ';' << point.x << ',' << point.y << ',' << point.z;
  if (!observation.structure_terminal.empty()) {
    stream << ";structure:";
    for (auto label : observation.structure_terminal) stream << static_cast<int>(label);
  }
  return sha256(stream.str());
}
void require(bool value, const char* message) {
  if (!value) throw Error(message);
}
void parity(const OpticalObservation& observation) {
  require(observation_fingerprint(observation) == legacy_fingerprint(observation),
          "legacy fingerprint mismatch");
}
}
int main() {
  try {
    OpticalObservation frame;
    frame.identity = {"depth", "one", "optical\\\"frame", "ros", "geometry", 1, 100};
    frame.uld_from_optical.stamp_ns = 100;
    parity(frame);
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double edge[] = {0., -0., 1., -1., 1e-4, 1e-5, 1e16, 1e17,
        std::numeric_limits<double>::max(), std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::min(), std::numeric_limits<double>::denorm_min(),
        inf, -inf, nan, -nan};
    for (double value : edge) frame.points_m.push_back({value, value, value});
    parity(frame);
    // Check random bit patterns, including subnormals and non-finite values.
    // Comparison is against the original text encoder, independent of the new one.
    std::mt19937_64 rng(271828);
    for (int chunk = 0; chunk < 10; ++chunk) {
      frame.points_m.clear();
      for (int i = 0; i < 10000; ++i) {
        auto bits = rng(); double value;
        std::memcpy(&value, &bits, sizeof(value));
        frame.points_m.push_back({value, -value, value});
      }
      parity(frame);
      frame.lidar_xyz = true;
      frame.structure_terminal.assign(frame.points_m.size(), 1);
      parity(frame);
      frame.lidar_xyz = false; frame.structure_terminal.clear();
    }
    frame.points_m = {{0., 0., .7}};
    ObservationStore store({"geometry", "artifact", 1., 1., 0., 1., {}},
                           .1, {}, "ros", "config");
    require(store.integrate(frame).status == "INTEGRATED", "first integration");
    const auto checkpoint = store.checkpoint();
    require(checkpoint.fingerprints.at({"depth", "one"}) == legacy_fingerprint(frame),
            "checkpoint legacy digest compatibility");
    require(store.integrate(frame).status == "ALREADY_PROCESSED", "exact retry");
    frame.points_m[0].x = .01;
    require(store.integrate(frame).status == "CONFLICT", "different point conflicts");
    std::cout << "fingerprint=pass edge16 random100000 RGBD/XYZ/labels checkpoint retry conflict\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
