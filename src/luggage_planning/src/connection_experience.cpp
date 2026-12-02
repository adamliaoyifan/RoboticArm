#include "luggage_planning/connection_experience.hpp"
#include <cmath>
#include <stdexcept>

namespace luggage_planning {
namespace {
// Charge conservative container/allocator overhead as well as retained values.
// Each context/path/row has its own allocation. All limits apply before mutation.
constexpr std::size_t CONTEXT_OVERHEAD = 512;
constexpr std::size_t PATH_OVERHEAD = 256;
constexpr std::size_t ROW_OVERHEAD = 128;
std::size_t path_bytes(const JointRows& rows, const std::string& source) {
  return PATH_OVERHEAD + source.size() + 1 + rows.size() * (ROW_OVERHEAD + 6*sizeof(double));
}
}

void ConnectionExperienceSession::open(const std::string& owner, std::uint64_t generation,
                                       std::size_t limit, std::uint64_t deadline_ns) {
  if (owner.empty() || owner.size() > 256 || !generation ||
      !deadline_ns || limit < CONTEXT_OVERHEAD+owner.size()+1 || limit > MAX_BYTES)
    throw std::invalid_argument("INVALID_CONNECTION_SESSION");
  if (active()) {
    if (owner != owner_ || generation != generation_ || limit != limit_ || deadline_ns != deadline_ns_)
      throw std::invalid_argument("CONNECTION_SESSION_BUSY_OR_CHANGED");
    return;
  }
  if (generation <= terminal_generation_)
    throw std::invalid_argument("CONNECTION_SESSION_TERMINAL_GENERATION");
  owner_ = owner;
  generation_ = generation;
  deadline_ns_ = deadline_ns;
  limit_ = limit;
  bytes_ = CONTEXT_OVERHEAD + owner_.size()+1;
  exhausted_ = bytes_ > limit_;
}

void ConnectionExperienceSession::close(const std::string& owner, std::uint64_t generation) {
  if (owner.empty() || owner.size()>256 || !generation)
    throw std::invalid_argument("INVALID_CONNECTION_SESSION_OWNER");
  if (!active()) {
    if (owner == terminal_owner_ && generation == terminal_generation_) return;
    if (!owner.empty() && owner.size()<=256 && generation>terminal_generation_) {
      terminal_generation_=generation;
      terminal_owner_=owner;
      return;
    }
    throw std::invalid_argument("NO_ACTIVE_CONNECTION_SESSION");
  }
  if (owner != owner_ || generation != generation_)
    throw std::invalid_argument("CONNECTION_SESSION_OWNER_MISMATCH");
  terminal_generation_ = generation_;
  terminal_owner_ = owner_;
  contexts_.clear();
  owner_.clear();
  bytes_ = path_count_ = 0;
  exhausted_ = false;
}

const ConnectionExperience* ConnectionExperienceSession::find(const std::string& context) const {
  auto found = contexts_.find(context);
  return active() && found != contexts_.end() ? &found->second : nullptr;
}

void ConnectionExperienceSession::clear_graph() {
  contexts_.clear();
  bytes_=active() ? CONTEXT_OVERHEAD+owner_.size()+1 : 0;
  path_count_=0;
  exhausted_=false;
}

bool ConnectionExperienceSession::retain(const std::string& context,
    const JointRows& rows, const std::string& source, const std::function<bool()>& stopped) {
  if (!active() || context.empty() || context.size() > 256 || source.empty() || source.size() > 4096
      || rows.size() < 2 || rows.size() > 50000)
    throw std::invalid_argument("INVALID_CHECKED_CONNECTION_EXPERIENCE");
  for (const auto& row : rows)
    if (row.size() != 6 || !std::isfinite(row[0]) || !std::isfinite(row[1]) ||
        !std::isfinite(row[2]) || !std::isfinite(row[3]) || !std::isfinite(row[4]) || !std::isfinite(row[5]))
      throw std::invalid_argument("INVALID_EXPERIENCE_JOINT_ROWS");
  if (exhausted_) return false;
  if (stopped && stopped()) return false;
  auto found = contexts_.find(context);
  if (found != contexts_.end()) {
    for (const auto& path : found->second.paths)
      if (path.rows == rows) return true;  // Complete exact path equality only.
  }
  const auto added = path_bytes(rows, source) + (found == contexts_.end() ? CONTEXT_OVERHEAD+context.size()+1 : 0);
  if (added > limit_ || bytes_ > limit_-added) {
    exhausted_ = true;
    return false;
  }
  CheckedConnectionExperience saved{rows,source};
  if (stopped && stopped()) return false;
  auto& experience = contexts_[context];
  if (found == contexts_.end()) bytes_ += CONTEXT_OVERHEAD+context.size()+1;
  // No geometric coordinate quantization or approximate endpoint deduplication.
  experience.paths.push_back(std::move(saved));
  bytes_ += path_bytes(rows,source);
  ++path_count_;
  if (stopped && stopped()) {
    experience.paths.pop_back();
    --path_count_;
    // Keep conservative charges for the vector/context allocations that may
    // survive rollback. No failed witness survives, and no prior path is lost.
    return false;
  }
  return true;
}
}  // namespace luggage_planning
