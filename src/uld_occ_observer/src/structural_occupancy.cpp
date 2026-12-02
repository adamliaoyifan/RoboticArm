#include "uld_occ_observer/structural_occupancy.hpp"
#include "uld_occ_observer/block_storage.hpp"

namespace uld_occ_observer {
BlockRegistry compose_structure(const UldDomain& domain, const BlockRegistry& sensor_blocks,
                               const StructuralOccupancy& structure) {
  BlockRegistry result = sensor_blocks;
  if (structure.cells.empty()) return result;
  OccupancyDiagnostic diagnostic(ProfileMode::Off);
  BlockUpdateBatch batch(BlockLayout(domain.shape()), result, diagnostic);
  for (const auto& cell : structure.cells)
    batch.write(cell, CellValue{0.f, true, false, true});
  batch.commit(result);
  return result;
}
}  // namespace uld_occ_observer
