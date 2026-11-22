#pragma once
#include "uld_occ_observer/verified_empty.hpp"
#include <yaml-cpp/yaml.h>

namespace uld_occ_observer {
VerifiedEmptyRegion verification_from_yaml(const YAML::Node& record);
YAML::Node verification_to_yaml(const VerifiedEmptyRegion& record);
}
