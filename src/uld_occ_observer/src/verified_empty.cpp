#include "uld_occ_observer/verified_empty.hpp"
#include "uld_occ_observer/block_storage.hpp"
#include "uld_occ_observer/observer.hpp"
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

namespace uld_occ_observer {
namespace {
bool hash(const std::string& v) {
  return v.size() == 64 && v.find_first_not_of("0123456789abcdef") == std::string::npos;
}
}
std::string verification_digest(const VerifiedEmptyRegion& r) {
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::setprecision(17);
  for (const auto* value : {&r.verification_id, &r.container_instance_id, &r.geometry_hash,
       &r.structure_model_sha256, &r.scene_revision, &r.calibration_sha256, &r.source_sha256,
       &r.verified_by, &r.source_kind, &r.clock_domain}) s << value->size() << ':' << *value;
  s << ':' << r.acquired_stamp_ns << ':' << r.expires_stamp_ns;
  for (auto v : {r.begin_container.x, r.begin_container.y, r.begin_container.z,
                r.end_container.x, r.end_container.y, r.end_container.z, r.uncertainty_m}) s << ':' << v;
  return sha256(s.str());
}
std::string verification_authority_digest(const std::map<std::string, VerifiedEmptyRegion>& active,
    const std::set<CellIndex>& invalidated) {
  if (active.empty()) return {};
  std::ostringstream out;
  for (const auto& entry : active) out << verification_digest(entry.second);
  for (const auto& cell : invalidated) out << ':' << cell.x << ',' << cell.y << ',' << cell.z;
  return sha256(out.str());
}
std::vector<CellIndex> verified_empty_cells(const UldDomain& domain,
    const StructuralOccupancy& structure, const VerifiedEmptyRegion& r, std::int64_t now_ns) {
  for (const auto* v : {&r.verification_id, &r.container_instance_id, &r.scene_revision, &r.verified_by})
    if (v->empty() || v->size() > 256) throw Error("INVALID_VERIFICATION_IDENTITY");
  if (r.clock_domain != "ros" || r.acquired_stamp_ns <= 0 ||
      r.expires_stamp_ns <= r.acquired_stamp_ns || now_ns < r.acquired_stamp_ns ||
      now_ns >= r.expires_stamp_ns) throw Error("VERIFICATION_NOT_CURRENT");
  if (r.source_kind != "survey" && r.source_kind != "operator_and_scan")
    throw Error("VERIFICATION_SCAN_SOURCE_REQUIRED");
  if (!hash(r.calibration_sha256) || !hash(r.source_sha256) ||
      r.geometry_hash != domain.descriptor().geometry_hash ||
      structure.model_sha256.empty() || r.structure_model_sha256 != structure.model_sha256 ||
      r.container_instance_id != structure.container_instance_id ||
      structure.scene_revision.empty() || !hash(structure.calibration_sha256) ||
      r.scene_revision != structure.scene_revision || r.calibration_sha256 != structure.calibration_sha256)
    throw Error("VERIFICATION_MODEL_MISMATCH");
  const auto a = r.begin_container, b = r.end_container;
  const auto u = r.uncertainty_m;
  if (!finite(a) || !finite(b) || !std::isfinite(u) || u < 0 ||
      a.x+2*u >= b.x || a.y+2*u >= b.y || a.z+2*u >= b.z)
    throw Error("INVALID_VERIFIED_REGION");
  std::vector<CellIndex> cells;
  const auto shape = domain.shape();
  const double h = domain.resolution()/2.;
  for (int z = 0; z < shape.z; ++z)
    for (int y = 0; y < shape.y; ++y)
      for (int x = 0; x < shape.x; ++x) {
        const CellIndex i{x,y,z};
        if (!domain.active(i)) continue;
        const auto c = domain.center(i);
        if (c.x-h >= a.x+u && c.y-h >= a.y+u && c.z-h >= a.z+u &&
            c.x+h <= b.x-u && c.y+h <= b.y-u && c.z+h <= b.z-u) cells.push_back(i);
      }
  if (cells.empty()) throw Error("VERIFIED_REGION_HAS_NO_COMPLETE_CELLS");
  return cells;
}
BlockRegistry compose_verified_empty(const UldDomain& domain, const BlockRegistry& sensor_blocks,
    const std::map<std::string, std::vector<CellIndex>>& verified_cells,
    const std::set<CellIndex>& invalidated_cells) {
  BlockRegistry result = sensor_blocks;
  if (verified_cells.empty()) return result;
  OccupancyDiagnostic diagnostic(ProfileMode::Off);
  const BlockLayout layout(domain.shape());
  BlockUpdateBatch batch(layout, result, diagnostic);
  for (const auto& entry : verified_cells)
    for (const auto& index : entry.second) {
      if (invalidated_cells.count(index)) continue;
      const auto address = layout.locate(index);
      const auto block = sensor_blocks.find(address.block_index);
      CellValue value;
      // A verification never rewrites a sensor value, even one currently free.
      if (block == sensor_blocks.end() || !block->second->read(address.local_offset, value))
        batch.write(index, CellValue{0.f, false, false, false, true});
    }
  batch.commit(result);
  return result;
}
}  // namespace uld_occ_observer
