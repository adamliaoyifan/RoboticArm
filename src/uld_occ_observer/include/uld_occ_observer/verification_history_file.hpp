#pragma once
#include "uld_occ_observer/verified_empty.hpp"

namespace uld_occ_observer {
// Exclusive process-owned tombstone journal. It never restores free authority.
class VerificationHistoryFile {
 public:
  explicit VerificationHistoryFile(std::string path);
  ~VerificationHistoryFile();
  VerificationHistoryFile(const VerificationHistoryFile&) = delete;
  VerificationHistoryFile& operator=(const VerificationHistoryFile&) = delete;
  std::vector<VerifiedEmptyRegion> read() const;
  void write(const std::vector<VerifiedEmptyRegion>& records) const;
 private:
  std::string path_;
  int lock_fd_{-1};
};
}
