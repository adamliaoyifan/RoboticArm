#pragma once

#include "luggage_planning/connection_search.hpp"
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace luggage_planning {

// A compact proposal graph made only from fully checked successful paths.
// It carries no validity verdict into a new native query. LazyPRM imports it
// as unchecked PlannerData; the native checker also checks every output row.
// OMPL query workspaces are temporary and are not retained by this owner.
struct CheckedConnectionExperience {
  JointRows rows;
  std::string source;
};
struct ConnectionExperience {
  std::vector<CheckedConnectionExperience> paths;
};

// One request owner at a time, with explicit terminal generations. Exact scene,
// model, snapshot, constraints and validator/config bytes form each context key.
// No fuzzy joint merging, cross-context lookup, disk database or failed trace.
class ConnectionExperienceSession {
public:
  static constexpr std::size_t MAX_BYTES = 256 * 1024 * 1024;
  void open(const std::string& owner, std::uint64_t generation, std::size_t limit,
            std::uint64_t deadline_ns);
  void close(const std::string& owner, std::uint64_t generation);
  void clear_graph();
  const ConnectionExperience* find(const std::string& context) const;
  // false stops expansion. Existing experience survives; resource pressure
  // does not establish infeasibility of this or any other connection.
  bool retain(const std::string& context, const JointRows& checked_vertices,
              const std::string& source, const std::function<bool()>& stopped = {});
  std::size_t bytes() const { return bytes_; }
  std::size_t path_count() const { return path_count_; }
  bool exhausted() const { return exhausted_; }
  bool active() const { return !owner_.empty(); }

private:
  std::string owner_;
  std::string terminal_owner_;
  std::uint64_t generation_ = 0, terminal_generation_ = 0;
  std::uint64_t deadline_ns_ = 0;
  std::size_t limit_ = 0, bytes_ = 0, path_count_ = 0;
  bool exhausted_ = false;
  std::map<std::string, ConnectionExperience> contexts_;
};
}  // namespace luggage_planning
