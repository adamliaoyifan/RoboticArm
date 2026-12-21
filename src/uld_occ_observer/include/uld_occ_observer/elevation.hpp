#pragma once

#include "uld_occ_observer/types.hpp"
#include <cmath>

namespace uld_occ_observer {
struct ElevationConfig {
  bool enabled{false};
  std::uint32_t history_scans{16};
  double step_reset_m{.05};
  std::uint32_t max_age_ms{1000};
  double consistency_band_m{.01};

  void validate() const {
    if (!history_scans || !max_age_ms || !std::isfinite(step_reset_m) || step_reset_m <= 0 ||
        !std::isfinite(consistency_band_m) || consistency_band_m < 0)
      throw Error("INVALID_ELEVATION_STATS");
  }
};

struct ElevationStats {
  double mean_z_container{};
  std::int64_t last_stamp_ns{};
  float var_z_m2{};
  std::uint32_t scan_count{};
  bool valid() const { return scan_count != 0; }

  // Report a step so the grid can forget the previous surface's incidence.
  bool observe(double z_container, std::int64_t stamp_ns, const ElevationConfig& config) {
    if (stamp_ns < last_stamp_ns) return false;
    const double delta = z_container - mean_z_container;
    const bool step = valid() && std::abs(delta) > config.step_reset_m;
    if (!valid() || step) {
      *this = {z_container, stamp_ns, 0, 1};
      return step;
    }
    if (scan_count < config.history_scans) ++scan_count;
    const double weight = 1. / scan_count;
    mean_z_container += weight * delta;
    var_z_m2 = (1. - weight) * (var_z_m2 + weight * delta * delta);
    last_stamp_ns = stamp_ns;
    return false;
  }
};
std::string elevation_digest(const std::vector<ElevationStats>& columns);
}  // namespace uld_occ_observer
