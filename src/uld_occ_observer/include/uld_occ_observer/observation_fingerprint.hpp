#pragma once
#include "uld_occ_observer/types.hpp"
#include <string>

namespace uld_occ_observer {
// Exact legacy classic-locale/defaultfloat/precision17 encoding. This digest
// detects conflicting retries; changing its encoding changes that contract.
std::string observation_fingerprint(const OpticalObservation& observation);
}  // namespace uld_occ_observer
