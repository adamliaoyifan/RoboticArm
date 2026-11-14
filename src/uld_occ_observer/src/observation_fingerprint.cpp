#include "uld_occ_observer/observation_fingerprint.hpp"
#include "uld_occ_observer/observer.hpp"
#include <charconv>
#include <iomanip>
#include <locale>
#include <sstream>

namespace uld_occ_observer {
namespace {
void append_coordinate(std::string& bytes, double value) {
  // Explicit precision selects the same %g rule as classic-locale defaultfloat.
  // Avoid the per-coordinate stream sentry/locale/virtual formatting overhead.
  char buffer[64];  // precision17 double + sign, decimal point and exponent
  const auto converted = std::to_chars(buffer, buffer + sizeof(buffer), value,
                                        std::chars_format::general, 17);
  if (converted.ec != std::errc{}) throw Error("FINGERPRINT_ENCODING_FAILURE");
  bytes.append(buffer, converted.ptr);
}
}
std::string observation_fingerprint(const OpticalObservation& observation) {
  // Keep the small metadata prefix byte-compatible, including quoted strings.
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(17);
  const auto& id = observation.identity;
  stream << id.stamp_ns << ':' << id.epoch << ':' << std::quoted(id.optical_frame)
         << std::quoted(id.clock_domain) << std::quoted(id.geometry_hash) << observation.lidar_xyz;
  for (double value : observation.uld_from_optical.rotation) stream << ':' << value;
  const auto& t = observation.uld_from_optical.translation;
  stream << ':' << t.x << ':' << t.y << ':' << t.z << ':' << observation.uld_from_optical.stamp_ns;
  std::string bytes = stream.str();
  for (const auto& point : observation.points_m) {
    bytes += ';'; append_coordinate(bytes, point.x);
    bytes += ','; append_coordinate(bytes, point.y);
    bytes += ','; append_coordinate(bytes, point.z);
  }
  if (!observation.structure_terminal.empty()) {
    bytes += ";structure:";
    for (auto label : observation.structure_terminal) bytes += std::to_string(static_cast<int>(label));
  }
  return sha256(bytes);
}
}  // namespace uld_occ_observer
