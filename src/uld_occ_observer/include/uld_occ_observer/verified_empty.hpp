#pragma once
#include "uld_occ_observer/structural_occupancy.hpp"
#include <map>
#include <set>

namespace uld_occ_observer {
// Container-absolute bounds describe independently verified clear space.
// Source uncertainty erodes these bounds; it never enlarges authorized space.
struct VerifiedEmptyRegion {
  std::string verification_id, container_instance_id, geometry_hash, structure_model_sha256;
  std::string scene_revision, calibration_sha256, source_sha256, verified_by;
  std::string source_kind, clock_domain;
  std::int64_t acquired_stamp_ns{}, expires_stamp_ns{};
  Vec3 begin_container, end_container;
  double uncertainty_m{};
};
std::string verification_digest(const VerifiedEmptyRegion& record);
std::string verification_authority_digest(const std::map<std::string, VerifiedEmptyRegion>& active,
    const std::set<CellIndex>& invalidated);
std::vector<CellIndex> verified_empty_cells(const UldDomain& domain,
    const StructuralOccupancy& structure, const VerifiedEmptyRegion& record,
    std::int64_t now_ns);
BlockRegistry compose_verified_empty(const UldDomain& domain, const BlockRegistry& sensor_blocks,
    const std::map<std::string, std::vector<CellIndex>>& verified_cells,
    const std::set<CellIndex>& invalidated_cells);
}  // namespace uld_occ_observer
