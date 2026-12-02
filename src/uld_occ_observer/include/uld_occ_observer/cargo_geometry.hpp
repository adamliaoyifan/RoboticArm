#pragma once
#include "uld_occ_observer/snapshot.hpp"
#include <string>
#include <set>
#include <map>
#include <vector>

namespace uld_occ_observer {
// Exact source-owned obstacle; voxel projection blocks historical free only.
// Unknown remains unknown. Model cells never confer measured support.
struct CargoGeometry {
  std::string object_id, phase, digest, previous_digest, record_json;
  std::string measurement_identity;
  // V2 identity covers the complete placed record, including its pose.
  std::string state_digest, operation_id, retained_identity, nominal_identity;

  std::uint64_t version{};
  Vec3 dimensions;
  RigidTransform container_from_collision;
};
CargoGeometry cargo_geometry_from_json(const std::string& record);
CargoGeometry cargo_state_from_json(const std::string& record);
bool cargo_overlaps_cell(const Vec3& center, double half, const CargoGeometry& object);
struct CargoShrinkProof {
  std::int64_t settled_stamp_ns{};
  std::set<CellIndex> clear_cells;
};
CargoShrinkProof cargo_shrink_proof_from_json(const std::string& text, const UldDomain& domain);
void verify_cargo_shrink(const CargoGeometry& before, const CargoGeometry& after,
    const CargoShrinkProof& proof, const UldDomain& domain,
    const std::map<CellIndex, std::int64_t>& free_since);
BlockRegistry compose_cargo_geometry(const UldDomain& domain, const BlockRegistry& input,
                                    const std::vector<CargoGeometry>& objects,
                                    std::vector<std::uint32_t>* sensor_free_indices = nullptr);
}  // namespace uld_occ_observer
