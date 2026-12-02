#pragma once
#include "uld_occ_observer/snapshot.hpp"

namespace uld_occ_observer {
// Preprojected once from the deployment description kernel. Both placement
// and full-arm motion read this exact occupancy through the owner's snapshot.
// It is not sensor evidence and cannot authorize a cargo support face.
struct StructuralOccupancy {
  std::string model_sha256, container_instance_id;
  std::vector<CellIndex> cells;
  // Optional deployment context; P2 requires both, P3 alone needs neither.
  std::string scene_revision, calibration_sha256;
};
BlockRegistry compose_structure(const UldDomain& domain, const BlockRegistry& sensor_blocks,
                               const StructuralOccupancy& structure);
}  // namespace uld_occ_observer
