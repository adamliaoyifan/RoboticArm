#pragma once
#include "uld_occ_observer/observer.hpp"
#include <filesystem>
#include <fstream>

namespace uld_occ_observer {
// Diagnostic-only, owned by one integration worker; never read by map/planning.
// Captures accepted source endpoints in the bottom active voxel layer, not a
// claim that the reflector is the floor or that every endpoint changed state.
class ObservationEvidence {
 public:
  ObservationEvidence(const std::filesystem::path& directory,
                      std::shared_ptr<const UldDomain> domain, DepthZConfig depth,
                      std::uint64_t byte_limit = 512ULL * 1024 * 1024);
  void record(const OpticalObservation& observation, const UpdateReceipt& receipt) noexcept;
  void close();
 private:
  std::filesystem::path directory_;
  std::shared_ptr<const UldDomain> domain_;
  DepthZConfig depth_;
  std::ofstream stream_;
  std::uint64_t limit_, bytes_{}, records_{}, integrated_{}, points_{};
  bool complete_{true}, closed_{};
  std::string error_;
};
}  // namespace uld_occ_observer
