#pragma once
#include <cmath>

namespace luggage_description {
inline bool combined_release_drop_allowed(double settlement_m, double gap_m, double cap_m) {
  return std::isfinite(cap_m) && cap_m > 0. && settlement_m >= 0. && gap_m >= 0. &&
         settlement_m + gap_m <= cap_m + 1e-9;
}
}  // namespace luggage_description
